// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

#include "perception_msgs/displays/image_observation/image_observation_display.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>

#include <QStringList>

#include <image_transport/image_transport.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/color_property.hpp>
#include <rviz_common/properties/editable_enum_property.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/ros_topic_property.hpp>
#include <rviz_common/properties/status_property.hpp>
#include <rviz_common/properties/string_property.hpp>

#include "perception_msgs_utils/object_access.hpp"

namespace perception_msgs {
namespace displays {

namespace {

using rviz_common::properties::StatusProperty;

constexpr const char* kAutoSensor = "auto";
constexpr double kMaxSyncWaitSeconds = 1.0;
// images kept for matching delayed observations: the last second, but at most this many
constexpr double kImageBufferSeconds = 1.0;
constexpr size_t kMaxBufferedImages = 60;

bool validStamp(const builtin_interfaces::msg::Time& stamp) {
  return stamp.sec >= 0 && stamp.nanosec < 1000000000u;
}

std::optional<uint64_t> sensorId(const std::string& text) {
  if (text.empty() || text.find_first_not_of("0123456789") != std::string::npos) return std::nullopt;
  try {
    return std::stoull(text);
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

}  // namespace

ImageObservationDisplay::ImageObservationDisplay() {
  using namespace rviz_common::properties;

  qos_profile = rclcpp::SensorDataQoS();
  topic_property_->subProp("Reliability Policy")->setValue("Best Effort");

  // camera image
  image_topic_property_ = new RosTopicProperty(
      "Image Topic", "", "sensor_msgs/msg/Image",
      "Camera image to draw the observations on (original resolution or uniformly resized). "
      "Leave empty to draw on a blank canvas.",
      this, SLOT(updateImageSubscription()), this);
  image_transport_property_ = new EditableEnumProperty(
      "Transport", "raw", "image_transport transport used to subscribe to the image topic.", image_topic_property_,
      SLOT(updateImageSubscription()), this);
  for (const char* transport : {"raw", "compressed", "zstd", "theora"}) image_transport_property_->addOption(transport);
  sync_property_ = new BoolProperty(
      "Synchronize", true,
      "Show the image whose stamp matches the observations; this lags behind by the detector latency. "
      "Disable to always show the newest image.",
      image_topic_property_, SLOT(queueRender()), this);
  sync_tolerance_property_ = new FloatProperty(
      "Tolerance [ms]", 20.0,
      "Maximum stamp difference between an observation and the shown image. Observations further off are stale.",
      image_topic_property_, SLOT(queueRender()), this);
  sync_tolerance_property_->setMin(0.0);
  image_alpha_property_ = new FloatProperty(
      "Opacity", 1.0, "Opacity of the camera image; lower it to make the annotations stand out.",
      image_topic_property_, SLOT(queueRender()), this);
  image_alpha_property_->setMin(0.0);
  image_alpha_property_->setMax(1.0);

  // filter
  filter_property_ = new Property("Filter", QVariant(), "Select which observations are drawn.", this);
  sensor_id_property_ = new EditableEnumProperty(
      "Sensor ID", kAutoSensor,
      "Camera whose observations are drawn. 'auto' follows the frame of the image topic, or picks the lowest "
      "sensor ID without an image topic.",
      filter_property_, SLOT(queueRender()), this);
  sensor_id_property_->addOption(kAutoSensor);
  min_existence_property_ = new FloatProperty(
      "Min Existence Probability", 0.0, "Hide objects below this existence probability.", filter_property_,
      SLOT(queueRender()), this);
  min_existence_property_->setMin(0.0);
  min_existence_property_->setMax(1.0);
  show_stale_property_ = new BoolProperty(
      "Show Stale", true,
      "Draw observations whose stamp does not match the shown image dashed and faded instead of hiding them.",
      filter_property_, SLOT(queueRender()), this);

  // appearance
  appearance_properties_ = new Property(
      "Appearance Properties", " ", "Different properties to modify the appearance of objects", this);

  box_property_ = new BoolProperty(
      "Bounding Box", true, "Draw the 2D bounding box.", appearance_properties_, SLOT(queueRender()), this);
  box_property_->setDisableChildrenIfFalse(true);
  box_line_width_property_ =
      new FloatProperty("Line Width", 2.0, "Box line width [px].", box_property_, SLOT(queueRender()), this);
  box_line_width_property_->setMin(0.5);

  mask_property_ = new BoolProperty(
      "Mask", true, "Draw the instance mask.", appearance_properties_, SLOT(queueRender()), this);
  mask_property_->setDisableChildrenIfFalse(true);
  mask_mode_property_ =
      new EnumProperty("Mode", "Filled + contour", "Mask style.", mask_property_, SLOT(queueRender()), this);
  mask_mode_property_->addOption("Filled", static_cast<int>(rendering::MaskMode::Filled));
  mask_mode_property_->addOption("Contour", static_cast<int>(rendering::MaskMode::Contour));
  mask_mode_property_->addOption("Filled + contour", static_cast<int>(rendering::MaskMode::FilledAndContour));
  mask_alpha_property_ =
      new FloatProperty("Opacity", 0.4, "Opacity of the mask fill.", mask_property_, SLOT(queueRender()), this);
  mask_alpha_property_->setMin(0.0);
  mask_alpha_property_->setMax(1.0);

  crop_property_ = new BoolProperty(
      "Crop", false,
      "Draw the observation crops at their image position. Without an image topic, this composes a mosaic of "
      "the crops.",
      appearance_properties_, SLOT(queueRender()), this);
  roi_property_ = new BoolProperty(
      "ROI", false, "Outline the image region covered by the crop and mask.", appearance_properties_,
      SLOT(queueRender()), this);

  label_property_ = new BoolProperty(
      "Label", true, "Draw a text label per observation.", appearance_properties_, SLOT(queueRender()), this);
  label_property_->setDisableChildrenIfFalse(true);
  label_format_property_ = new StringProperty(
      "Format", "{id} {class} {class_prob}",
      "Placeholders: {id} object ID, {class} most probable class, {class_prob} its probability, "
      "{exist} existence probability, {sensor} sensor ID.",
      label_property_, SLOT(queueRender()), this);
  font_size_property_ =
      new IntProperty("Font Size", 13, "Label font size [px].", label_property_, SLOT(queueRender()), this);
  font_size_property_->setMin(6);
  font_size_property_->setMax(72);

  info_property_ = new BoolProperty(
      "Info Overlay", true, "Show sensor, frame, object count and image synchronization in the top-left corner.",
      appearance_properties_, SLOT(queueRender()), this);

  color_mode_property_ = new EnumProperty(
      "Color Mode", "By class",
      "By class: configurable class colors; traffic lights show their light state. "
      "By object ID / By sensor: distinct colors per object or camera. Fixed: one color for all.",
      appearance_properties_, SLOT(updateColorVisibility()), this);
  color_mode_property_->addOption("By class", static_cast<int>(ColorMode::ByClass));
  color_mode_property_->addOption("By object ID", static_cast<int>(ColorMode::ByObjectId));
  color_mode_property_->addOption("By sensor", static_cast<int>(ColorMode::BySensor));
  color_mode_property_->addOption("Fixed", static_cast<int>(ColorMode::Fixed));
  using Class = perception_msgs::msg::ObjectClassification;
  for (const auto type : {Class::PEDESTRIAN, Class::BICYCLE, Class::MOTORCYCLE, Class::CAR, Class::UTILITY,
                          Class::BUS, Class::ANIMAL, Class::VRU, Class::MICRO, Class::UNKNOWN}) {
    const QString name = rendering::classificationName(type);
    classification_color_properties_[type] =
        new ColorProperty(name, rendering::defaultClassificationColor(type),
                          "Color of objects with classification " + name + ".", color_mode_property_,
                          SLOT(queueRender()), this);
  }
  Class sign;
  sign.type = Class::TRAFFIC_SIGN;
  sign.probability = 1.0;
  perception_msgs::msg::ObjectState sign_state;
  sign_state.classifications = {sign};
  traffic_sign_color_property_ =
      new ColorProperty("TRAFFIC_SIGN", rendering::defaultObjectColor(sign_state), "Color of traffic signs.",
                        color_mode_property_, SLOT(queueRender()), this);
  fixed_color_property_ = new ColorProperty("Color", QColor(0, 255, 25), "Color of all observations.",
                                            color_mode_property_, SLOT(queueRender()), this);
  updateColorVisibility();
}

ImageObservationDisplay::~ImageObservationDisplay() { unsubscribeImage(); }

void ImageObservationDisplay::onInitialize() {
  RTDClass::onInitialize();
  image_topic_property_->initialize(context_->getRosNodeAbstraction());

  // RViz hosts the widget in a dock panel named after the display (dockable, floatable, saved in the config)
  // and shows/hides it together with the display.
  widget_ = std::make_unique<ImageObservationWidget>();
  widget_->setWindowTitle(getName());
  setAssociatedWidget(widget_.get());
}

void ImageObservationDisplay::reset() {
  RTDClass::reset();
  object_list_.reset();
  images_.clear();
  known_sensor_ids_.clear();
  sync_reference_stamp_.reset();
  sync_wait_started_.reset();
  sync_image_difference_ms_ = std::numeric_limits<double>::infinity();
  dirty_ = true;
}

void ImageObservationDisplay::onEnable() {
  RTDClass::onEnable();
  subscribeImage();
  dirty_ = true;
}

void ImageObservationDisplay::onDisable() {
  RTDClass::onDisable();
  unsubscribeImage();
}

void ImageObservationDisplay::processMessage(perception_msgs::msg::ObjectListWithObservation::ConstSharedPtr msg) {
  object_list_ = msg;
  if (!validStamp(msg->header.stamp))
    setStatus(StatusProperty::Warn, "Object timestamp", "Invalid object-list timestamp; using observation timestamps.");
  else
    deleteStatus("Object timestamp");

  std::set<uint64_t> sensor_ids;
  for (const auto& entry : msg->objects)
    if (!entry.observation.image.empty() && entry.object.state.sensor_id.size() == 1)
      sensor_ids.insert(entry.object.state.sensor_id.front());
  updateSensorOptions(sensor_ids);
  dirty_ = true;
}

void ImageObservationDisplay::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
  if (!validStamp(msg->header.stamp)) {
    setStatus(StatusProperty::Warn, "Image timestamp", "Image with invalid timestamp ignored.");
    return;
  }
  deleteStatus("Image timestamp");
  const bool frame_changed = images_.empty() || images_.back()->header.frame_id != msg->header.frame_id;
  images_.push_back(msg);
  const rclcpp::Time newest(msg->header.stamp);
  while (images_.size() > kMaxBufferedImages ||
         (newest - rclcpp::Time(images_.front()->header.stamp)).seconds() > kImageBufferSeconds)
    images_.pop_front();

  // Repaint synchronized views only when a late image can improve the current match.
  if (!synchronized() || !object_list_ || frame_changed || !sync_reference_stamp_ ||
      std::abs((rclcpp::Time(msg->header.stamp) - *sync_reference_stamp_).seconds()) * 1e3 < sync_image_difference_ms_)
    dirty_ = true;
}

void ImageObservationDisplay::update(float wall_dt, float ros_dt) {
  RTDClass::update(wall_dt, ros_dt);
  if (dirty_ && isEnabled()) dirty_ = !render();
}

void ImageObservationDisplay::queueRender() { dirty_ = true; }

bool ImageObservationDisplay::synchronized() const { return sync_property_->getBool(); }

void ImageObservationDisplay::updateColorVisibility() {
  const auto mode = static_cast<ColorMode>(color_mode_property_->getOptionInt());
  for (auto& [type, property] : classification_color_properties_) property->setHidden(mode != ColorMode::ByClass);
  traffic_sign_color_property_->setHidden(mode != ColorMode::ByClass);
  fixed_color_property_->setHidden(mode != ColorMode::Fixed);
  dirty_ = true;
}

void ImageObservationDisplay::updateImageSubscription() {
  unsubscribeImage();
  images_.clear();
  sync_wait_started_.reset();
  if (isEnabled()) subscribeImage();
  dirty_ = true;
}

void ImageObservationDisplay::subscribeImage() {
  if (!context_ || image_topic_property_->isEmpty()) {
    deleteStatus("Image");
    return;
  }
  try {
    auto node = context_->getRosNodeAbstraction().lock()->get_raw_node();
    image_subscriber_ = image_transport::create_subscription(
        node.get(), image_topic_property_->getTopicStd(),
        [this](const sensor_msgs::msg::Image::ConstSharedPtr& msg) { imageCallback(msg); },
        image_transport_property_->getStdString(), rmw_qos_profile_sensor_data);
    setStatus(StatusProperty::Ok, "Image", "Subscribed to " + image_topic_property_->getTopic());
  } catch (const std::exception& e) {
    setStatus(StatusProperty::Error, "Image", QString("Error subscribing: ") + e.what());
  }
}

void ImageObservationDisplay::unsubscribeImage() { image_subscriber_.shutdown(); }

void ImageObservationDisplay::updateSensorOptions(const std::set<uint64_t>& sensor_ids) {
  const size_t before = known_sensor_ids_.size();
  known_sensor_ids_.insert(sensor_ids.begin(), sensor_ids.end());
  if (known_sensor_ids_.size() == before) return;
  sensor_id_property_->clearOptions();
  sensor_id_property_->addOption(kAutoSensor);
  for (const auto id : known_sensor_ids_) sensor_id_property_->addOptionStd(std::to_string(id));
}

ImageObservationDisplay::Selection ImageObservationDisplay::selectObservations(
    const std::optional<std::string>& image_frame) const {
  Selection selection;
  if (!object_list_) return selection;

  std::vector<const perception_msgs::msg::ObjectWithObservation*> candidates;
  const double min_existence = min_existence_property_->getFloat();
  for (const auto& entry : object_list_->objects) {
    if (entry.object.existence_probability < min_existence || entry.observation.image.empty()) continue;
    try {
      selection.frames.insert(object_access::imageView(entry).header.frame_id);
      candidates.push_back(&entry);
    } catch (const std::exception&) {
      ++selection.invalid;
    }
  }
  const auto text = sensor_id_property_->getStdString();
  const bool automatic = text == kAutoSensor || text.empty();
  auto selected_sensor = automatic ? std::optional<uint64_t>{} : sensorId(text);
  if (!automatic && !selected_sensor) return selection;
  const bool match_frame = automatic && image_frame.has_value();
  if (automatic && !match_frame && !candidates.empty()) {
    selected_sensor = (*std::min_element(candidates.begin(), candidates.end(), [](const auto* a, const auto* b) {
      return a->object.state.sensor_id.front() < b->object.state.sensor_id.front();
    }))->object.state.sensor_id.front();
  }
  for (const auto* entry : candidates) {
    const auto image = object_access::imageView(*entry);
    const bool selected =
        match_frame ? image.header.frame_id == *image_frame : selected_sensor && image.sensor_id == *selected_sensor;
    if (!selected) continue;
    rendering::ImageObservationAnnotation annotation;
    annotation.observation = entry;
    annotation.color = annotationColor(*entry);
    annotation.label = formatLabel(*entry);
    annotation.details = formatDetails(*entry);
    selection.annotations.push_back(annotation);
    const rclcpp::Time stamp(image.header.stamp);
    if (!selection.reference_stamp || stamp > *selection.reference_stamp) selection.reference_stamp = stamp;
    if (!selection.source_width) {
      selection.source_width = image.image_width;
      selection.source_height = image.image_height;
    }
  }
  return selection;
}

sensor_msgs::msg::Image::ConstSharedPtr ImageObservationDisplay::findImage(const rclcpp::Time& stamp,
                                                                          double& dt_ms) const {
  sensor_msgs::msg::Image::ConstSharedPtr best;
  dt_ms = std::numeric_limits<double>::infinity();
  for (const auto& image : images_) {
    if (!validStamp(image->header.stamp)) continue;
    const double dt = std::abs((rclcpp::Time(image->header.stamp) - stamp).seconds()) * 1e3;
    if (dt < dt_ms) {
      dt_ms = dt;
      best = image;
    }
  }
  return best;
}

QString ImageObservationDisplay::formatLabel(const perception_msgs::msg::ObjectWithObservation& entry) const {
  const auto& object = entry.object;
  const auto classification = perception_msgs::object_access::getClassWithHighestProbability(object);
  QString text = label_format_property_->getString();
  text.replace("{id}", QString::number(object.id));
  text.replace("{class}", rendering::objectClassName(object.state));
  text.replace("{class_prob}",
               classification.probability >= 0.0 ? QString::number(classification.probability, 'f', 2) : QString());
  text.replace("{exist}", QString::number(object.existence_probability, 'f', 2));
  text.replace("{sensor}", QString::number(object.state.sensor_id.front()));
  return text.simplified();
}

QString ImageObservationDisplay::formatDetails(const perception_msgs::msg::ObjectWithObservation& entry) const {
  const auto& object = entry.object;
  const auto image = object_access::imageView(entry);
  QStringList lines;
  lines << QString("Object %1: %2").arg(object.id).arg(rendering::objectClassName(object.state));

  auto classifications = object.state.classifications;
  std::sort(classifications.begin(), classifications.end(),
            [](const auto& a, const auto& b) { return a.probability > b.probability; });
  QStringList classes;
  for (size_t i = 0; i < std::min<size_t>(classifications.size(), 3); ++i)
    classes << QString("%1 %2")
                   .arg(rendering::classificationName(classifications[i].type))
                   .arg(classifications[i].probability, 0, 'f', 2);
  if (!classes.isEmpty()) lines << "Classes: " + classes.join(", ");

  lines << QString("Existence %1  ·  sensor %2").arg(object.existence_probability, 0, 'f', 2).arg(image.sensor_id);
  const auto& box = image.bounding_box;
  lines << QString("Box %1 × %2 px at (%3, %4), %5°")
               .arg(box.size_x, 0, 'f', 1)
               .arg(box.size_y, 0, 'f', 1)
               .arg(box.center.position.x, 0, 'f', 1)
               .arg(box.center.position.y, 0, 'f', 1)
               .arg(box.center.theta * 180.0 / M_PI, 0, 'f', 1);
  const auto payload = [](const sensor_msgs::msg::Image& pixels) {
    return pixels.data.empty() ? QString("none") : QString("%1 × %2").arg(pixels.width).arg(pixels.height);
  };
  lines << QString("ROI %1 × %2 at (%3, %4)  ·  crop %5  ·  mask %6")
               .arg(image.roi.width)
               .arg(image.roi.height)
               .arg(image.roi.x_offset)
               .arg(image.roi.y_offset)
               .arg(payload(image.crop))
               .arg(payload(image.mask));
  lines << QString("Frame %1  ·  stamp %2.%3")
               .arg(QString::fromStdString(image.header.frame_id))
               .arg(image.header.stamp.sec)
               .arg(image.header.stamp.nanosec, 9, 10, QChar('0'));
  return lines.join('\n');
}

QColor ImageObservationDisplay::annotationColor(const perception_msgs::msg::ObjectWithObservation& entry) const {
  const auto& object = entry.object;
  switch (static_cast<ColorMode>(color_mode_property_->getOptionInt())) {
    case ColorMode::ByObjectId: return rendering::colorForId(object.id);
    case ColorMode::BySensor: return rendering::colorForId(object.state.sensor_id.front());
    case ColorMode::Fixed: return fixed_color_property_->getColor();
    case ColorMode::ByClass:
    default:
      if (object_access::isTrafficSignClass(object_access::bestClass(object.state)))
        return traffic_sign_color_property_->getColor();
      if (object_access::isTrafficLightClass(object_access::bestClass(object.state)))
        return rendering::defaultObjectColor(object.state);
      const auto type = perception_msgs::object_access::getClassWithHighestProbability(object).type;
      const auto color = classification_color_properties_.find(
          type == perception_msgs::msg::ObjectClassification::UNCLASSIFIED
              ? perception_msgs::msg::ObjectClassification::UNKNOWN : type);
      return color != classification_color_properties_.end() ? color->second->getColor()
                                                            : rendering::defaultClassificationColor(type);
  }
}

rendering::ImageObservationStyle ImageObservationDisplay::currentStyle() const {
  rendering::ImageObservationStyle style;
  style.draw_box = box_property_->getBool();
  style.box_line_width = box_line_width_property_->getFloat();
  style.draw_mask = mask_property_->getBool();
  style.mask_mode = static_cast<rendering::MaskMode>(mask_mode_property_->getOptionInt());
  style.mask_alpha = mask_alpha_property_->getFloat();
  style.draw_crop = crop_property_->getBool();
  style.draw_roi = roi_property_->getBool();
  style.draw_label = label_property_->getBool();
  style.font_pixel_size = font_size_property_->getInt();
  return style;
}

bool ImageObservationDisplay::render() {
  if (!widget_) return true;

  const bool sync = synchronized();
  const double tolerance_ms = sync_tolerance_property_->getFloat();
  const bool use_images = !images_.empty();

  // sensor selection; 'auto' follows the frame of the image stream
  std::optional<std::string> image_frame;
  if (use_images) image_frame = images_.back()->header.frame_id;
  Selection selection = selectObservations(image_frame);

  const std::string sensor_text = sensor_id_property_->getStdString();
  const bool automatic = sensor_text == kAutoSensor || sensor_text.empty();
  if (!automatic && !sensorId(sensor_text)) {
    setStatus(StatusProperty::Error, "Filter", "Sensor ID must be 'auto' or an unsigned integer.");
  } else if (automatic && image_frame && selection.annotations.empty() && !selection.frames.empty()) {
    // 'auto' found nothing for the image: name the frames that are available instead
    QStringList frames;
    for (const auto& frame_id : selection.frames) frames << QString::fromStdString(frame_id);
    setStatus(StatusProperty::Warn, "Filter",
              QString("No observations in image frame '%1'; available: %2. Select a Sensor ID to draw them anyway.")
                  .arg(QString::fromStdString(*image_frame))
                  .arg(frames.join(", ")));
  } else {
    deleteStatus("Filter");
  }

  if (selection.invalid > 0)
    setStatus(StatusProperty::Warn, "Observation",
              QString("%1 drawn, %2 invalid observations skipped")
                  .arg(selection.annotations.size())
                  .arg(selection.invalid));
  else if (object_list_)
    setStatus(StatusProperty::Ok, "Observation", QString("%1 drawn").arg(selection.annotations.size()));

  // reference time: newest selected observation, otherwise the object list itself
  std::optional<rclcpp::Time> reference = selection.reference_stamp;
  if (!reference && object_list_ && validStamp(object_list_->header.stamp))
    reference = rclcpp::Time(object_list_->header.stamp);
  sync_reference_stamp_ = reference;
  sync_image_difference_ms_ = std::numeric_limits<double>::infinity();

  // choose the canvas image
  if (!use_images || !sync || !reference) sync_wait_started_.reset();
  sensor_msgs::msg::Image::ConstSharedPtr canvas_msg;
  if (use_images) {
    if (!sync || !reference) {
      canvas_msg = images_.back();
      deleteStatus("Synchronization");
    } else {
      double dt_ms = 0.0;
      canvas_msg = findImage(*reference, dt_ms);
      sync_image_difference_ms_ = dt_ms;
      if (dt_ms <= tolerance_ms) {
        sync_wait_started_.reset();
        setStatus(StatusProperty::Ok, "Synchronization", QString("Image matched (%1 ms)").arg(dt_ms, 0, 'f', 1));
      } else {
        // the matching image may still be in flight: wait a moment before falling back to the nearest one
        const bool newer_image_exists = rclcpp::Time(images_.back()->header.stamp) > *reference;
        const auto now = std::chrono::steady_clock::now();
        if (!sync_wait_started_) sync_wait_started_ = now;
        // New object lists must not restart the wait while the image stream remains behind.
        const double waited = std::chrono::duration<double>(now - *sync_wait_started_).count();
        if (!newer_image_exists && waited < kMaxSyncWaitSeconds) return false;
        setStatus(StatusProperty::Warn, "Synchronization",
                  QString("No image within tolerance, nearest is %1 ms off").arg(dt_ms, 0, 'f', 1));
      }
    }
  }

  QImage canvas_image;
  if (canvas_msg) {
    std::string error;
    canvas_image = rendering::toQImage(*canvas_msg, &error);
    if (canvas_image.isNull())
      setStatus(StatusProperty::Error, "Image", QString::fromStdString("Cannot display image: " + error));
    else if (!image_topic_property_->isEmpty())
      setStatus(StatusProperty::Ok, "Image", "Receiving " + image_topic_property_->getTopic());
  }

  // drawing one camera's observations onto another camera's image is almost always a misconfiguration
  const auto foreign =
      canvas_msg ? std::find_if(selection.annotations.begin(), selection.annotations.end(),
                                [&](const auto& a) {
                                  return a.observation->object.state.header.frame_id != canvas_msg->header.frame_id;
                                })
                 : selection.annotations.end();
  if (foreign != selection.annotations.end())
    setStatus(StatusProperty::Warn, "Frame",
              QString::fromStdString("Observation in frame '" + foreign->observation->object.state.header.frame_id +
                                     "' drawn on image in frame '" + canvas_msg->header.frame_id + "'"));
  else
    deleteStatus("Frame");

  // stale = observation not taken at the time of the shown canvas
  std::optional<rclcpp::Time> canvas_stamp = reference;
  if (canvas_msg) canvas_stamp = rclcpp::Time(canvas_msg->header.stamp);
  if (canvas_stamp) {
    for (auto& annotation : selection.annotations) {
      const rclcpp::Time stamp(annotation.observation->object.state.header.stamp);
      annotation.stale = std::abs((stamp - *canvas_stamp).seconds()) * 1e3 > tolerance_ms;
    }
  }
  const auto stale = std::count_if(selection.annotations.begin(), selection.annotations.end(),
                                   [](const auto& a) { return a.stale; });
  if (!show_stale_property_->getBool()) {
    selection.annotations.erase(std::remove_if(selection.annotations.begin(), selection.annotations.end(),
                                               [](const auto& a) { return a.stale; }),
                                selection.annotations.end());
  }

  QString info;
  if (info_property_->getBool() && object_list_) {
    QStringList parts;
    if (!selection.annotations.empty()) {
      const auto& state = selection.annotations.front().observation->object.state;
      parts << QString("Sensor %1").arg(state.sensor_id.front()) << QString::fromStdString(state.header.frame_id);
    }
    parts << QString("%1 objects").arg(selection.annotations.size());
    if (stale > 0) parts << QString("%1 stale").arg(stale) + (show_stale_property_->getBool() ? "" : " hidden");
    if (canvas_msg)
      parts << (sync && reference ? QString("Δt %1 ms").arg(sync_image_difference_ms_, 0, 'f', 1)
                                  : QStringLiteral("latest image"));
    info = parts.join("  ·  ");
  }

  // canvas geometry; keeps the last known size so the view does not jump when a frame has no observations
  if (!canvas_image.isNull()) {
    last_source_size_ = canvas_image.size();
  } else if (selection.source_width > 0) {
    last_source_size_ = QSize(static_cast<int>(selection.source_width), static_cast<int>(selection.source_height));
  }

  ImageObservationFrame frame;
  frame.image = std::move(canvas_image);
  frame.image_opacity = image_alpha_property_->getFloat();
  frame.annotations = std::move(selection.annotations);
  frame.style = currentStyle();
  frame.keep_alive = object_list_;
  frame.info = std::move(info);
  if (frame.image.isNull() && !object_list_) {
    frame.message = image_topic_property_->isEmpty() ? QStringLiteral("Waiting for object list")
                                                     : QStringLiteral("Waiting for image or object list");
  } else {
    // without any geometry yet (empty lists, no image), fall back to a common camera aspect ratio
    frame.source_size = last_source_size_.isValid() ? last_source_size_ : QSize(1280, 720);
  }
  widget_->setFrame(std::move(frame));
  return true;
}

}  // namespace displays
}  // namespace perception_msgs

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(perception_msgs::displays::ImageObservationDisplay, rviz_common::Display)

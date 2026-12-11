# Constant names are also the string class IDs in Detection2D results.
# Keep published names and numeric IDs stable.
# When names share a code, declare the preferred name last.
uint8 UNCLASSIFIED=0    # unknown classification
uint8 PEDESTRIAN=1      # persons on foot (walking, standing, running, sitting, lying) without a dedicated mobility device such as a wheelchair or stroller
uint8 BICYCLE=2         # bicycles and their riders
uint8 MOTORBIKE=3       # --- DEPRECATED; USE MOTORCYCLE
uint8 MOTORCYCLE=3      # motorized two-wheel vehicles and their riders
uint8 CAR=4             # standard passenger cars for personal transport
uint8 TRUCK=5           # --- DEPRECATED; USE UTILITY
uint8 UTILITY=5         # commercial & utility vehicles like trucks, trailers, construction vehicles, agricultural/utility vehicles, and other large road vehicles
uint8 VAN=6             # --- DEPRECATED; USE CAR
uint8 BUS=7             # vehicles designed to carry many passengers such as urban buses, articulated buses, and bus trailers
uint8 ANIMAL=8          # animals that may influence traffic
uint8 ROAD_OBSTACLE=9   # --- DEPRECATED
uint8 TRAIN=10          # --- DEPRECATED; USE UTILITY
uint8 TRAILER=11        # --- DEPRECATED; USE UTILITY
uint8 VRU=12            # vulnerable road users that typically move on sidewalks such as wheelchairs and strollers, except pedestrians
uint8 MICRO=13          # micro-mobility devices typically used on bike lanes or the road (e.g., kick-scooters, Segways, hoverboards) with their riders
uint8 CAR_UNION=50      # --- DEPRECATED; USE CAR
uint8 TRUCK_UNION=51    # --- DEPRECATED; USE UTILITY
uint8 BIKE_UNION=52     # --- DEPRECATED; USE MULTIPLE PROBABILISTIC CLASSIFICATIONS
uint8 UNKNOWN=100       # definitely none of the other defined classes

# Traffic-light classes: TRAFFIC_LIGHT_<COLOR>[_<PICTOGRAM>]; no pictogram means a circular light.
# Compound states have their own classes; do not reduce simultaneous signals to a driving decision.
uint8 TRAFFIC_LIGHT=101  # traffic light with unknown or unclassified state
uint8 TRAFFIC_LIGHT_OFF=102
uint8 TRAFFIC_LIGHT_RED_FLASHING=103
uint8 TRAFFIC_LIGHT_YELLOW_FLASHING=104
uint8 TRAFFIC_LIGHT_RED=105
uint8 TRAFFIC_LIGHT_RED_STRAIGHT=106
uint8 TRAFFIC_LIGHT_RED_LEFT=107
uint8 TRAFFIC_LIGHT_RED_RIGHT=108
uint8 TRAFFIC_LIGHT_RED_STRAIGHT_LEFT=109
uint8 TRAFFIC_LIGHT_RED_STRAIGHT_RIGHT=110
uint8 TRAFFIC_LIGHT_RED_PEDESTRIAN=111
uint8 TRAFFIC_LIGHT_RED_BICYCLE=112
uint8 TRAFFIC_LIGHT_RED_PEDESTRIAN_BICYCLE=113
uint8 TRAFFIC_LIGHT_RED_OTHER=114
uint8 TRAFFIC_LIGHT_RED_YELLOW=115
uint8 TRAFFIC_LIGHT_RED_YELLOW_STRAIGHT=116
uint8 TRAFFIC_LIGHT_RED_YELLOW_LEFT=117
uint8 TRAFFIC_LIGHT_RED_YELLOW_RIGHT=118
uint8 TRAFFIC_LIGHT_RED_YELLOW_STRAIGHT_LEFT=119
uint8 TRAFFIC_LIGHT_RED_YELLOW_STRAIGHT_RIGHT=120
uint8 TRAFFIC_LIGHT_RED_YELLOW_BICYCLE=121
uint8 TRAFFIC_LIGHT_RED_YELLOW_OTHER=122
uint8 TRAFFIC_LIGHT_YELLOW=123
uint8 TRAFFIC_LIGHT_YELLOW_STRAIGHT=124
uint8 TRAFFIC_LIGHT_YELLOW_LEFT=125
uint8 TRAFFIC_LIGHT_YELLOW_RIGHT=126
uint8 TRAFFIC_LIGHT_YELLOW_STRAIGHT_LEFT=127
uint8 TRAFFIC_LIGHT_YELLOW_STRAIGHT_RIGHT=128
uint8 TRAFFIC_LIGHT_YELLOW_BICYCLE=129
uint8 TRAFFIC_LIGHT_YELLOW_OTHER=130
uint8 TRAFFIC_LIGHT_GREEN=131
uint8 TRAFFIC_LIGHT_GREEN_STRAIGHT=132
uint8 TRAFFIC_LIGHT_GREEN_LEFT=133
uint8 TRAFFIC_LIGHT_GREEN_RIGHT=134
uint8 TRAFFIC_LIGHT_GREEN_STRAIGHT_LEFT=135
uint8 TRAFFIC_LIGHT_GREEN_STRAIGHT_RIGHT=136
uint8 TRAFFIC_LIGHT_GREEN_PEDESTRIAN=137
uint8 TRAFFIC_LIGHT_GREEN_BICYCLE=138
uint8 TRAFFIC_LIGHT_GREEN_PEDESTRIAN_BICYCLE=139
uint8 TRAFFIC_LIGHT_GREEN_OTHER=140

# Traffic-sign classes: 43 GTSRB classes; each comment gives the sign number of the German StVO.
uint8 TRAFFIC_SIGN=150   # traffic sign with unknown or unclassified type
uint8 TRAFFIC_SIGN_STOP=151                                       # StVO sign 206
uint8 TRAFFIC_SIGN_GIVE_WAY=152                                   # StVO sign 205
uint8 TRAFFIC_SIGN_PRIORITY_ROAD=153                              # StVO sign 306
uint8 TRAFFIC_SIGN_PRIORITY_AT_NEXT_INTERSECTION=154              # StVO sign 301
uint8 TRAFFIC_SIGN_NO_ENTRY=155                                   # StVO sign 267
uint8 TRAFFIC_SIGN_NO_VEHICLES=156                                # StVO sign 250
uint8 TRAFFIC_SIGN_NO_GOODS_VEHICLES_OVER_3_5_T=157               # StVO sign 253
uint8 TRAFFIC_SIGN_NO_OVERTAKING=158                              # StVO sign 276
uint8 TRAFFIC_SIGN_NO_OVERTAKING_GOODS_VEHICLES=159               # StVO sign 277
uint8 TRAFFIC_SIGN_END_NO_OVERTAKING=160                          # StVO sign 280
uint8 TRAFFIC_SIGN_END_NO_OVERTAKING_GOODS_VEHICLES=161           # StVO sign 281
uint8 TRAFFIC_SIGN_END_ALL_SPEED_AND_OVERTAKING_RESTRICTIONS=162  # StVO sign 282
uint8 TRAFFIC_SIGN_SPEED_LIMIT_20_KMH=163                         # StVO sign 274
uint8 TRAFFIC_SIGN_SPEED_LIMIT_30_KMH=164                         # StVO sign 274
uint8 TRAFFIC_SIGN_SPEED_LIMIT_50_KMH=165                         # StVO sign 274
uint8 TRAFFIC_SIGN_SPEED_LIMIT_60_KMH=166                         # StVO sign 274
uint8 TRAFFIC_SIGN_SPEED_LIMIT_70_KMH=167                         # StVO sign 274
uint8 TRAFFIC_SIGN_SPEED_LIMIT_80_KMH=168                         # StVO sign 274
uint8 TRAFFIC_SIGN_SPEED_LIMIT_100_KMH=169                        # StVO sign 274
uint8 TRAFFIC_SIGN_SPEED_LIMIT_120_KMH=170                        # StVO sign 274
uint8 TRAFFIC_SIGN_END_SPEED_LIMIT_80_KMH=171                     # StVO sign 278
uint8 TRAFFIC_SIGN_DANGER=172                                     # StVO sign 101
uint8 TRAFFIC_SIGN_CURVE_LEFT=173                                 # StVO sign 103
uint8 TRAFFIC_SIGN_CURVE_RIGHT=174                                # StVO sign 103
uint8 TRAFFIC_SIGN_DOUBLE_CURVE_FIRST_LEFT=175                    # StVO sign 105
uint8 TRAFFIC_SIGN_UNEVEN_ROAD=176                                # StVO sign 112
uint8 TRAFFIC_SIGN_SLIPPERY_ROAD=177                              # StVO sign 114
uint8 TRAFFIC_SIGN_ROAD_NARROWS_RIGHT=178                         # StVO sign 121
uint8 TRAFFIC_SIGN_ROAD_WORKS=179                                 # StVO sign 123
uint8 TRAFFIC_SIGN_TRAFFIC_SIGNALS=180                            # StVO sign 131
uint8 TRAFFIC_SIGN_PEDESTRIANS=181                                # StVO sign 133
uint8 TRAFFIC_SIGN_CHILDREN=182                                   # StVO sign 136
uint8 TRAFFIC_SIGN_CYCLISTS=183                                   # StVO sign 138
uint8 TRAFFIC_SIGN_ICE_OR_SNOW=184                                # StVO sign 101-51
uint8 TRAFFIC_SIGN_WILD_ANIMALS=185                               # StVO sign 142
uint8 TRAFFIC_SIGN_TURN_RIGHT=186                                 # StVO sign 209
uint8 TRAFFIC_SIGN_TURN_LEFT=187                                  # StVO sign 209
uint8 TRAFFIC_SIGN_STRAIGHT_AHEAD=188                             # StVO sign 209
uint8 TRAFFIC_SIGN_STRAIGHT_OR_RIGHT=189                          # StVO sign 214
uint8 TRAFFIC_SIGN_STRAIGHT_OR_LEFT=190                           # StVO sign 214
uint8 TRAFFIC_SIGN_KEEP_RIGHT=191                                 # StVO sign 222
uint8 TRAFFIC_SIGN_KEEP_LEFT=192                                  # StVO sign 222
uint8 TRAFFIC_SIGN_ROUNDABOUT=193                                 # StVO sign 215

uint8 type

# P(class | object exists); separate from existence probability and geometric quality.
float64 probability

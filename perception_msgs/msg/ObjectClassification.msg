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

# Traffic-light classes.
uint8 TRAFFIC_LIGHT=101  # traffic light with unknown or unclassified state
uint8 TRAFFIC_LIGHT_OFF=102
uint8 TRAFFIC_LIGHT_RED=103
uint8 TRAFFIC_LIGHT_YELLOW=104
uint8 TRAFFIC_LIGHT_GREEN=105
uint8 TRAFFIC_LIGHT_RED_YELLOW=106
uint8 TRAFFIC_LIGHT_LEFT_RED=107
uint8 TRAFFIC_LIGHT_LEFT_RED_STRAIGHT=108
uint8 TRAFFIC_LIGHT_RED_RIGHT=109
uint8 TRAFFIC_LIGHT_RED_STRAIGHT=110
uint8 TRAFFIC_LIGHT_RED_UP_LEFT=111
uint8 TRAFFIC_LIGHT_RED_RIGHT_STRAIGHT=112
uint8 TRAFFIC_LIGHT_RED_UP_RIGHT=113

# Traffic-sign classes.
uint8 TRAFFIC_SIGN=128   # traffic sign with unknown or unclassified type
uint8 TRAFFIC_SIGN_STOP=129
uint8 TRAFFIC_SIGN_GIVE_WAY=130
uint8 TRAFFIC_SIGN_PRIORITY_ROAD=131
uint8 TRAFFIC_SIGN_PRIORITY_AT_NEXT_INTERSECTION=132
uint8 TRAFFIC_SIGN_NO_ENTRY=133
uint8 TRAFFIC_SIGN_NO_VEHICLES=134
uint8 TRAFFIC_SIGN_NO_GOODS_VEHICLES_OVER_3_5_T=135
uint8 TRAFFIC_SIGN_NO_OVERTAKING=136
uint8 TRAFFIC_SIGN_NO_OVERTAKING_GOODS_VEHICLES=137
uint8 TRAFFIC_SIGN_END_NO_OVERTAKING=138
uint8 TRAFFIC_SIGN_END_NO_OVERTAKING_GOODS_VEHICLES=139
uint8 TRAFFIC_SIGN_END_ALL_SPEED_AND_OVERTAKING_RESTRICTIONS=140
uint8 TRAFFIC_SIGN_SPEED_LIMIT_20_KMH=141
uint8 TRAFFIC_SIGN_SPEED_LIMIT_30_KMH=142
uint8 TRAFFIC_SIGN_SPEED_LIMIT_50_KMH=143
uint8 TRAFFIC_SIGN_SPEED_LIMIT_60_KMH=144
uint8 TRAFFIC_SIGN_SPEED_LIMIT_70_KMH=145
uint8 TRAFFIC_SIGN_SPEED_LIMIT_80_KMH=146
uint8 TRAFFIC_SIGN_SPEED_LIMIT_100_KMH=147
uint8 TRAFFIC_SIGN_SPEED_LIMIT_120_KMH=148
uint8 TRAFFIC_SIGN_END_SPEED_LIMIT_80_KMH=149
uint8 TRAFFIC_SIGN_DANGER=150
uint8 TRAFFIC_SIGN_CURVE_LEFT=151
uint8 TRAFFIC_SIGN_CURVE_RIGHT=152
uint8 TRAFFIC_SIGN_DOUBLE_CURVE_FIRST_LEFT=153
uint8 TRAFFIC_SIGN_UNEVEN_ROAD=154
uint8 TRAFFIC_SIGN_SLIPPERY_ROAD=155
uint8 TRAFFIC_SIGN_ROAD_NARROWS_RIGHT=156
uint8 TRAFFIC_SIGN_ROAD_WORKS=157
uint8 TRAFFIC_SIGN_TRAFFIC_SIGNALS=158
uint8 TRAFFIC_SIGN_PEDESTRIANS=159
uint8 TRAFFIC_SIGN_CHILDREN=160
uint8 TRAFFIC_SIGN_CYCLISTS=161
uint8 TRAFFIC_SIGN_ICE_OR_SNOW=162
uint8 TRAFFIC_SIGN_WILD_ANIMALS=163
uint8 TRAFFIC_SIGN_TURN_RIGHT=164
uint8 TRAFFIC_SIGN_TURN_LEFT=165
uint8 TRAFFIC_SIGN_STRAIGHT_AHEAD=166
uint8 TRAFFIC_SIGN_STRAIGHT_OR_RIGHT=167
uint8 TRAFFIC_SIGN_STRAIGHT_OR_LEFT=168
uint8 TRAFFIC_SIGN_KEEP_RIGHT=169
uint8 TRAFFIC_SIGN_KEEP_LEFT=170
uint8 TRAFFIC_SIGN_ROUNDABOUT=171

uint8 type

float64 probability

# MuJoCo body 하나의 world 자세/속도.
# set 요청에서는 pose만 의미 있고(twist는 초기 속도로 적용, 기본 0),
# get 응답에서는 pose(xpos/xquat)와 twist(cvel: angular, linear)가 채워진다.
string name                 # MJCF body 이름 (예: apple, base_footprint)
geometry_msgs/Pose pose     # world 프레임
geometry_msgs/Twist twist   # world 프레임, body 원점 기준

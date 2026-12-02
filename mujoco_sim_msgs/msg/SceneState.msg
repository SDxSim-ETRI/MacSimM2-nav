# 모든 body의 world 자세/속도 스냅샷. 배열 인덱스 = MuJoCo body id = SceneSchema.body_names 인덱스.
# mj_step 직후 메인 스레드에서 한 번에 복사하므로 한 메시지 안의 body들은 같은 시각의 상태다.
std_msgs/Header header          # stamp = 시뮬 시각(/clock 기준), frame_id = "world"
uint64 frame                    # 발행 순번 (0부터)
float64 sim_time                # mjData.time (초)
geometry_msgs/Pose[] poses      # body 원점 world 자세 — xpos, xquat(w,x,y,z)
geometry_msgs/Twist[] twists    # body 원점 world 속도 — mj_objectVelocity(flg_local=0):
                                #   angular = 각속도(rad/s), linear = 원점 선속도(m/s)

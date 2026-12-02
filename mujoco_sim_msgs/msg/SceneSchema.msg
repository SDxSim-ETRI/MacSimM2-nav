# 씬(MJCF 모델)의 body 목록. SceneState의 poses/twists 배열 인덱스가 이 순서를 따르며,
# 인덱스는 MuJoCo body id와 같다(0 = world). 모델이 바뀌지 않는 한 불변이므로
# transient_local QoS로 한 번만 발행한다 — 늦게 붙은 구독자도 마지막 메시지를 받는다.
string model_name        # MJCF <mujoco model="..."> 이름
string[] body_names      # body 이름 (이름이 없는 body는 "body<id>")
int32[] parent_ids       # 부모 body 인덱스 (world 자신은 0). 렌더러가 계층을 세울 때 쓴다
bool[] has_dof           # 그 body 서브트리 루트에 조인트가 있어 움직일 수 있는지
                         #   (false = 고정 가구처럼 시뮬 내내 자세가 변하지 않는 body)

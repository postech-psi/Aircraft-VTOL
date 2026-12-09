# drone_control 코드 가이드

경로·임무 코드는 두 계열로 나누어 문서화했다.

- `README_Q.md`: `q_*.py` 쿼드로터, 시험, 안전, 시스템 식별 계열
- `README_NON_Q.md`: `q_`가 붙지 않은 기존 VTOL, Dubins 경로 계열

새 쿼드로터 경로는 `README_Q.md`, 기존 MC/FW 전환 VTOL 경로는 `README_NON_Q.md`를 먼저 참고한다. 두 계열은 같은 ROS 토픽 이름을 일부 공유하므로 동시에 launch할 때 publisher 충돌 여부를 반드시 확인한다.

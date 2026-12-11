# 협동1 HW — D_3조

두산 M0609 협동로봇 실습 과제를 일자별로 정리한 저장소입니다.
**D_3은 조 번호이며, day2/day3는 실습 차시입니다.**

| 폴더 | 내용 | 실행 환경 |
| --- | --- | --- |
| `day2_gear_block_drl` | Day 2 블록 정렬·선기어 작업 DRL 원본 | DART Platform / 두산 제어기 |
| `day3_gear_block_python` | Day 3 ROS 2 Python 변환 코드 및 그리퍼 테스트 | Ubuntu 24.04, ROS 2 Jazzy, 두산 ROS 2 드라이버 |

## 파일 구성

```text
day2_gear_block_drl/
  D_3_drl_block_pick_n_place.py
  D_3_drl_sun_gear.py
day3_gear_block_python/
  package.xml
  setup.py
  setup.cfg
  resource/rokey
  rokey/
    D_3_drl_block_pick_n_place.py
    D_3_drl_sun_gear.py
    grip_test.py
```

Day 2의 `.py` 확장자는 과제 제출 파일명 규칙입니다. 내용은 DART에서 내보낸 DRL 원본이며 일반 Python/ROS 2 프로그램이 아닙니다.
Day 3의 `D_3_drl_...` 파일명은 제출명을 유지한 것으로, 내용은 ROS 2 Python 코드입니다.

## 현재 코드 상태

- Day 2: 바탕화면의 2026-12-09 DRL 원본을 복사하고 TCP 이름만 `GripperDA_v1`로 바꿨습니다.
- Day 3 블록: 베이스 -Z 방향 8N 힘제어로 접근하고, 초기 힘 대비 Z 힘 변화 2.5N 이상에서 접촉 높이를 기록합니다.
- Day 3 선기어: 순응제어 상태에서 베이스 -Z로 최대 1.5mm씩 하강하며 단계별 회전합니다. 힘 변화 10N 이상이면 추가 하강을 보류하고 회전만 수행합니다. 10N은 목표 힘을 인가하는 설정이 아닙니다.
- Day 3 그리퍼: 홈 이동 후 열기·닫기 3회, 서비스 연결 및 응답 확인과 DI 피드백 출력이 포함돼 있습니다.
- 최신 코드의 빌드와 실제 작업 성공 여부는 구분합니다. 특히 현재 선기어 단계 하강 복귀 버전은 실제 조립 성공을 검증하지 않은 상태입니다.

실행 방법은 각 폴더의 README를 참고하세요. 로봇은 자동으로 실행되지 않습니다.

## D_3 블록 정렬 개발 기록

[블록 정렬 프로젝트](projects/d3_block_sort/README.md)에서 알고리즘, 실험별 소요 시간, 기준 버전을 확인할 수 있습니다.

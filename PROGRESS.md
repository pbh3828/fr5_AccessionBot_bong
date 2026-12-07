# AccessionBot 진행 상황 (2026-12-07 기준)

## 프로젝트
- 이름: AccessionBot (검체 접수·판독 자동화 셀), 개인 프로젝트
- 기간: 2026-12-08 ~ 12-23 (12-23 시연)
- 저장소: https://github.com/pbh3828/fr5_AccessionBot_bong (develop + feature/*, 마일스톤 통과 시 main)
- 하드웨어: FR5, DH PGEA-100-40(손가락 그대로), D435 손목, C922 검사대 고정
- 소프트웨어: Ubuntu 22.04, ROS 2 Humble, MoveIt 2 + 직접 만든 FR5 드라이버 노드(FAIRINO Python SDK), rclpy 상태 기계, FastAPI 대시보드, SQLite
- 정한 것: 가짜 노드 안 씀, py_trees 안 씀(상태 기계), 캡 열기·닫기 안 함

## 문서 (docs/)
- P01 기획서 v0.3: docs/01시나리오기획서_1.pdf
- P02 서비스 시나리오 명세서 v0.1: docs/02시나리오명세서.pdf
- P03 요구사항 명세서 v0.1: docs/03요구사항명세서.pdf
- 다음: P04 시스템 설계서(12-09~10, M1 전), P06 측정표(실측값 + cell.yaml)

## 일정
- M0 12-08~09 MoveIt 2 실물 구동 (공식 fairino_hardware 하루만 시도 → 안 되면 직접 드라이버)
- M1 12-10~12 튜브 하나 옮기기 / M2 12-13~15 검사대 판정 / M3 12-16~18 전체 흐름(필수 끝)
- M4 12-19~21 선택(PatchCore, 낙하 복구, 카세트) / M5 12-21~22 시험·문서 / M6 12-23 시연

## 구매
- 쿠팡 SPL 50ml 튜브 2묶음, 11번가 현대마이크로 랙 2개, 다이소 바구니·라벨지·식용색소

## 다음에 할 일
- [x] develop 브랜치 만들고 P01~P03 PDF 올리기
- [ ] main 브랜치 만들기 (M0 통과 시 develop에서)
- [ ] MoveIt 2 설정 + FR5 드라이버 노드 코드 골격

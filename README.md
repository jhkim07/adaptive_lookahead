# Adaptive Lookahead Pure Pursuit

F1TENTH 스타일 레이싱을 위한 **Adaptive Lookahead Pure Pursuit** 알고리즘 구현

맵 기반 충돌 검사를 통해 각 웨이포인트별 최적의 lookahead 거리를 오프라인으로 계산하여, 기존 속도 기반 lookahead 방식 대비 향상된 트래킹 성능을 제공합니다.

---

## 📁 프로젝트 구조

```
adaptive_lookahead/
├── src/                          # Python 소스 코드
│   ├── __init__.py
│   ├── adaptive_lookahead.py     # 적응형 lookahead 라벨 할당
│   ├── generate_center_raceline.py  # 센터라인/레이스라인 생성
│   ├── simulate_pure_pursuit.py  # Pure Pursuit 시뮬레이션
│   ├── compare_metrics.py        # Baseline vs Adaptive 비교
│   └── utils/                    # 유틸리티 모듈
│       ├── __init__.py
│       ├── math_utils.py         # 수학 함수
│       ├── map_loader.py         # 맵 로딩
│       ├── paths.py              # 경로 관리
│       └── vehicle_params.py     # 차량 파라미터
│
├── config/                       # 설정 파일
│   ├── maps/                     # 맵 YAML 파일
│   │   └── Budapest_map.yaml
│   └── vehicle/                  # 차량 설정
│       └── f1tenth_vehicle.yaml
│
├── data/                         # 데이터 파일
│   ├── maps/                     # 맵 이미지 (.png)
│   │   └── Budapest_map.png
│   └── racelines/                # 레이스라인 CSV
│
├── output/                       # 출력 파일
│   ├── diagnostics/              # 시뮬레이션 진단 CSV
│   ├── plots/                    # 비교 플롯
│   └── overlays/                 # 맵 오버레이 이미지
│
├── scripts/                      # 실행 스크립트
│   ├── run_all.sh               # 전체 파이프라인 실행
│   ├── run_compare.sh           # Baseline vs Adaptive 비교
│   └── setup_conda.sh           # Conda 환경 설정
│
├── requirements.txt              # Python 의존성
└── README.md
```

---

## 🚀 시작하기

### 1. 환경 설정

```bash
# Conda 환경 생성 (권장)
bash scripts/setup_conda.sh

# 또는 pip으로 직접 설치
pip install -r requirements.txt
```

### 2. 빠른 실행 (전체 파이프라인)

```bash
# Baseline vs Adaptive 전체 비교 실행
bash scripts/run_compare.sh
```

---

## 📖 상세 사용법: 레이스라인 생성부터 분석까지

### Step 1: 센터라인 및 레이스라인 생성

ROS 맵 이미지에서 트랙을 추출하고, 차량 제약 조건을 고려한 시간 최적 레이스라인을 생성합니다.

```bash
python -m src.generate_center_raceline \
  --map_yaml config/maps/Budapest_map.yaml \
  --vehicle_yaml config/vehicle/f1tenth_vehicle.yaml \
  --out_prefix Budapest
```

**입력:**
- `--map_yaml`: ROS 맵 YAML 파일 (이미지 경로, 해상도, 원점 정보 포함)
- `--vehicle_yaml`: 차량 파라미터 YAML 파일

**출력:**
- `data/racelines/Budapest_centerline.csv`: 트랙 센터라인 (x_m, y_m)
- `data/racelines/Budapest_raceline_vehicleaware.csv`: 시간 최적 레이스라인 (x_m, y_m, theta_rad, kappa_1pm, v_mps)
- `output/overlays/Budapest_overlay.png`: 맵 + 센터라인 + 레이스라인 시각화

**주요 옵션:**
```bash
--obs_threshold 200    # 장애물 픽셀 임계값 (0~255)
--dilate_radius 2      # 장애물 확장 반경 (픽셀)
--quick                # 빠른 테스트 모드 (정밀도 낮춤)
```

---

### Step 2: Adaptive Lookahead 라벨 할당

각 웨이포인트에서 최적의 lookahead 거리를 계산합니다. 맵 기반 충돌 검사와 목적 함수 최적화를 통해 결정됩니다.

```bash
python -m src.adaptive_lookahead \
  --in_csv data/racelines/Budapest_raceline_vehicleaware.csv \
  --map_yaml config/maps/Budapest_map.yaml \
  --out_csv data/racelines/Budapest_raceline_vehicleaware_ld.csv \
  --objective CONVEX \
  --beta 0.6
```

**입력:**
- `--in_csv`: Step 1에서 생성된 레이스라인 CSV
- `--map_yaml`: 충돌 검사에 사용할 맵

**출력:**
- CSV 파일에 `ld_m` 컬럼 추가 (웨이포인트별 lookahead 거리)

**주요 옵션:**
```bash
--objective VEL        # 목적 함수: 출구 속도 최대화
--objective DEV        # 목적 함수: 경로 이탈 최소화
--objective CONVEX     # 목적 함수: 속도와 이탈의 가중 조합 (권장)
--beta 0.6             # CONVEX 가중치 (0=이탈 최소화, 1=속도 최대화)
--ld_candidates 0.6 0.9 1.2 1.6 2.0  # Lookahead 거리 후보값 (m)
--wheelbase 0.245      # 차량 휠베이스 (m)
```

---

### Step 3: Pure Pursuit 시뮬레이션

#### 3-1. Baseline 시뮬레이션 (속도 기반 Lookahead)

전통적인 속도 비례 lookahead 방식으로 시뮬레이션합니다.

```bash
python -m src.simulate_pure_pursuit \
  --ref_csv data/racelines/Budapest_raceline_vehicleaware.csv \
  --map_yaml config/maps/Budapest_map.yaml \
  --ld_mode speed \
  --save_prefix baseline \
  --use_steer_slowdown
```

#### 3-2. Adaptive 시뮬레이션 (사전 계산된 Lookahead)

Step 2에서 계산된 웨이포인트별 lookahead 거리를 사용합니다.

```bash
python -m src.simulate_pure_pursuit \
  --ref_csv data/racelines/Budapest_raceline_vehicleaware_ld.csv \
  --map_yaml config/maps/Budapest_map.yaml \
  --ld_mode column \
  --ld_column ld_m \
  --save_prefix adaptive \
  --use_steer_slowdown
```

**출력:**
- `output/diagnostics/<prefix>_diagnostics.csv`: 시뮬레이션 로그
- `output/plots/<prefix>_cte.png`: Cross-Track Error 그래프
- `output/plots/<prefix>_speed.png`: 속도 그래프
- `output/plots/<prefix>_steer.png`: 조향각 그래프
- `output/overlays/<prefix>_map_raceline_pp.png`: 트래킹 시각화

**주요 옵션:**
```bash
# Lookahead 모드
--ld_mode speed        # 속도 비례: Ld = ld_min + ld_kv * v
--ld_mode fixed        # 고정 거리: Ld = ld_fixed
--ld_mode column       # CSV 컬럼에서 읽기

# Lookahead 파라미터
--ld_min 0.5           # 최소 lookahead (m)
--ld_kv 0.25           # 속도 계수
--ld_fixed 1.0         # 고정 lookahead (m)
--ld_column ld_m       # CSV 컬럼명

# 차량 파라미터
--wheelbase 0.245      # 휠베이스 (m)
--delta_max_deg 30.0   # 최대 조향각 (deg)

# 속도 제약
--a_acc 2.0            # 최대 가속도 (m/s²)
--a_brake 4.0          # 최대 감속도 (m/s²)
--a_lat_max 7.5        # 최대 횡가속도 (m/s²)

# 시뮬레이션
--dt 0.01              # 시뮬레이션 타임스텝 (s)
--t_end 80.0           # 시뮬레이션 종료 시간 (s)

# 조향 감속 (코너링 시 속도 감소)
--use_steer_slowdown   # 활성화
--slowdown_gain 0.5    # 감속 게인
--v_floor 1.0          # 최저 속도 (m/s)
```

---

### Step 4: 성능 비교 분석

Baseline과 Adaptive 시뮬레이션 결과를 비교 분석합니다.

```bash
python -m src.compare_metrics \
  --baseline output/diagnostics/baseline_diagnostics.csv \
  --adaptive output/diagnostics/adaptive_diagnostics.csv \
  --out_prefix compare
```

**출력:**
- `output/compare_metrics.csv`: 성능 메트릭 테이블
- `output/compare_metrics.json`: 성능 메트릭 (JSON)
- `output/plots/compare_speed.png`: 속도 비교 그래프
- `output/plots/compare_cte.png`: CTE 비교 그래프
- `output/plots/compare_steer.png`: 조향 비교 그래프

**분석 메트릭:**
| 메트릭 | 설명 |
|--------|------|
| `sim_time` | 시뮬레이션 시간 |
| `mean_speed` | 평균 속도 |
| `max_speed` | 최대 속도 |
| `mean_cte` | 평균 Cross-Track Error |
| `max_cte` | 최대 CTE |
| `rms_cte` | RMS CTE |
| `mean_steer_rad` | 평균 조향각 |
| `steer_sat_ratio` | 조향 포화 비율 |

---

## ⚙️ 설정 파일 상세

### 맵 설정 (`config/maps/Budapest_map.yaml`)

```yaml
image: ../../data/maps/Budapest_map.png  # 맵 이미지 경로 (상대/절대)
resolution: 0.06446                       # 해상도 (m/pixel)
origin: [-60.23, -21.69, 0.0]            # 원점 [x, y, yaw]
negate: 0
occupied_thresh: 0.45
free_thresh: 0.196
```

### 차량 설정 (`config/vehicle/f1tenth_vehicle.yaml`)

```yaml
vehicle:
  width_m: 0.296         # 차량 폭 (m)
  wheelbase_m: 0.245     # 휠베이스 (m)
  delta_max_deg: 30.0    # 최대 조향각 (deg)

safety:
  boundary_margin_m: 0.015  # 벽과의 안전 마진 (m)

dynamics:
  mu: 0.8                # 마찰 계수
  g: 9.81                # 중력 가속도
  a_acc_max: 4.0         # 최대 가속도 (m/s²)
  a_brake_max: 7.0       # 최대 감속도 (m/s²)
  v_global_max: 12.0     # 최대 속도 (m/s)

profile:
  use_friction_ellipse: true  # 마찰 타원 사용
  v_min: 0.3                  # 최소 속도 (m/s)
  eps_kappa: 1.0e-6           # 곡률 epsilon

solver:
  n_points: 600          # 레이스라인 점 개수
  maxiter: 120           # 최적화 반복 횟수
  ftol: 1.0e-4           # 수렴 허용 오차
  lam_smooth: 1.5e-3     # 스무딩 가중치
  print_every: 5         # 로그 출력 주기
```

---

## 🎯 알고리즘 개요

### Adaptive Lookahead Label Assignment (Algorithm 1)

각 웨이포인트 $i$에서 최적의 lookahead 거리 $L_d^*$를 결정:

1. **후보 탐색**: 여러 $L_d$ 후보에 대해 시뮬레이션 수행
2. **충돌 검사**: 맵 기반으로 경로 안전성 확인
3. **목적 함수 평가**:
   - VEL: $\max v_{exit}$ (출구 속도 최대화)
   - DEV: $\min \int CTE \, dt$ (경로 이탈 최소화)
   - CONVEX: $\beta \cdot v_{exit} - (1-\beta) \cdot \delta$ (가중 조합)
4. **최적 선택**: 가장 높은 점수의 $L_d$ 선택

### Pure Pursuit 제어

- Ackermann 기하학 기반 조향각 계산
- 횡가속도 제한 속도 프로파일
- 조향 감속 (옵션)

---

## 📊 출력 파일 요약

| 경로 | 설명 |
|------|------|
| `data/racelines/*_centerline.csv` | 트랙 센터라인 |
| `data/racelines/*_raceline_vehicleaware.csv` | 시간 최적 레이스라인 |
| `data/racelines/*_raceline_vehicleaware_ld.csv` | + Adaptive lookahead |
| `output/diagnostics/*_diagnostics.csv` | 시뮬레이션 진단 데이터 |
| `output/plots/compare_*.png` | Baseline vs Adaptive 비교 |
| `output/overlays/*_overlay.png` | 맵 + 레이스라인 시각화 |
| `output/compare_metrics.csv` | 성능 메트릭 테이블 |

---

## 📚 참고 문헌

이 프로젝트는 다음 논문을 기반으로 구현되었습니다:

**Adaptive Lookahead Pure-Pursuit for Autonomous Racing**

> Varundev Sukhil and Madhur Behl, "Adaptive Lookahead Pure-Pursuit for Autonomous Racing," arXiv preprint arXiv:2111.08873, 2021.

- 📄 **논문**: [arXiv:2111.08873](https://arxiv.org/abs/2111.08873)

```bibtex
@misc{sukhil2021adaptivelookaheadpurepursuitautonomous,
      title={Adaptive Lookahead Pure-Pursuit for Autonomous Racing}, 
      author={Varundev Sukhil and Madhur Behl},
      year={2021},
      eprint={2111.08873},
      archivePrefix={arXiv},
      primaryClass={cs.RO},
      url={https://arxiv.org/abs/2111.08873}, 
}
```

---

## 📝 라이선스

MIT License

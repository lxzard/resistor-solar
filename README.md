# ☀️ 학교 태양광 발전량 예측 (resistor-solar)

기상 예보로 학교 태양광 발전량을 1~3일 앞서 예측하고, 직접 만든 일사량 측정기로 예측을 검증하는 프로젝트입니다.

🌐 **웹사이트:** https://resistor-solar.vercel.app/

## 구성

```mermaid
flowchart TB
    subgraph 발전량 예측
        A[ECMWF 기상 예보<br/>Open-Meteo] --> B[collector-v2.py<br/>GitHub Actions]
    end
    subgraph 일사량 측정
        C[측정용 태양전지] --> D[ESP32 측정기<br/>Wi-Fi 전송]
    end
    B --> E[(Firebase<br/>Realtime Database)]
    D --> E
    E --> F[웹사이트<br/>Vercel]
```

- **예측:** GitHub Actions가 하루 4번(03:30, 09:30, 15:30, 21:30 KST) 예보를 받아 발전량을 계산해 Firebase에 저장
- **측정:** ESP32 측정기가 1분마다 태양전지 단락 전류와 온도를 재고 10분마다 전송
- **웹사이트:** Firebase 값이 바뀌면 화면이 바로 갱신

## 예측 모델

1·2·3일 전 예보마다 따로 학습한 다중 선형 회귀 모델입니다.

```
발전량(kWh) = b₀ + b₁·sin(2π·d/365.25) + b₂·cos(2π·d/365.25) + b₃·G + b₄·G·T
```

`d` 연중 일수 · `G` ECMWF 일 합계 일사량(kWh/m²) · `T` 일평균 기온(°C). 계수는 [`model_coefficients.json`](model_coefficients.json)에 있습니다.

| 모델 | 평균 오차 (전체 기간) | 평균 오차 (검증 기간) | R² (검증 기간) |
|---|---|---|---|
| 1일 전 | 54.2 kWh | 42.6 kWh | 0.85 |
| 2일 전 | 66.2 kWh | 48.3 kWh | 0.85 |
| 3일 전 | 72.3 kWh | 65.0 kWh | 0.74 |

검증 기간은 학습에 쓰지 않은 2026.11.5~12.21입니다.

## 일사량 측정기

일사량계는 비싸서, 태양전지의 단락 전류가 일사량에 비례하는 성질을 이용해 직접 만들었습니다.

- ESP32 + INA219(전류) + DS18B20(패널 온도)
- 발전 패널 2장 + MPPT 충전 모듈 + 18650 배터리로 자체 전원
- 기상청 인천 관측소(ASOS) 일사량과 비교해 보정 (예비 보정계수 0.28 mA/(W/m²))

<p>
  <img src="img/meter-top.jpg" width="49%" alt="위에서 본 측정기">
  <img src="img/meter-deployed.jpg" width="49%" alt="설치된 측정기">
</p>

## 제작 과정

1. **데이터 수집:** 행정실 서버 화면을 촬영해 OCR로 일 발전량 389일치(2025.9.26~2026.10.23)를 모으고, 꺼 둔 날과 이상치를 제외
2. **모델 학습:** 처음엔 기상청 관측 일사량으로 학습했지만, 실제로는 예보값을 넣게 되므로 ECMWF 예보 일사량·기온으로 다시 학습. Orange에서 선형 회귀·트리·랜덤 포레스트를 비교해 선형 회귀 선택
3. **검증:** 학습 후 모은 11~12월 데이터로 성능이 유지되는지 확인
4. **측정기 제작:** 회로 설계 → 제작·설치 → 시험 측정. 밤에 값이 튀는 문제를 찾아 INA219 칩 내부 평균을 끄고 ESP32에서 직접 평균을 내도록 수정
5. **오차 원인 분석:** 측정 일사량으로 오차를 나눠 보니 기상 예보 오차가 약 77%, 모델 오차가 약 23% (4일간 데이터 기준)
6. **웹사이트:** 예측 수집 코드를 GitHub Actions로 자동 실행하고, Firebase와 연결한 웹사이트를 Vercel로 배포

## 파일

| 경로 | 내용 |
|---|---|
| `index.html` | 웹사이트 (발전량 예측 · 일사량 측정기 · 작동 원리) |
| `admin.html` | 측정 시작·중지 등 관리 페이지 |
| `collector-v2.py` | 예보 수집과 발전량 예측 |
| `model_coefficients.json` | 모델 계수와 오차 범위 |
| `data/` | ECMWF 예보·기상 학습 데이터 |
| `.github/workflows/` | 자동 실행 설정 |
| `img/` | 측정기 사진 |
| `solar_meter/` | 측정기 펌웨어 (ESP32, Arduino) |

펌웨어를 쓰려면 `solar_meter/secrets.example.h`를 `secrets.h`로 복사해 Wi-Fi·Firebase·설치 위치를 채우세요. `secrets.h`는 `.gitignore`에 있어 올라가지 않습니다.

## 사용 기술

Python · GitHub Actions · Firebase Realtime Database · Vercel · Chart.js · ESP32 (Arduino) · Orange

## 만든 사람

- **연구 진행:** [lxzard](https://github.com/lxzard)
- **코드 작성 도움:** Claude (Anthropic)

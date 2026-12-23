// secrets.example.h — 이 파일을 같은 폴더에 secrets.h로 복사한 뒤 값을 채우세요.
// secrets.h는 .gitignore에 들어 있어 GitHub에 올라가지 않습니다.
#pragma once

// Wi-Fi (이름은 자동 검색, 비밀번호만 입력)
const char* WIFI_PASSWORD     = "";

// Firebase (기기용 계정)
const char* FIREBASE_EMAIL    = "";   // 기기용 로그인 이메일
const char* FIREBASE_PASSWORD = "";   // 기기용 로그인 비밀번호
const char* FIREBASE_API_KEY  = "";   // 웹 API 키 (웹사이트 firebaseConfig.apiKey)
const char* FIREBASE_DB_URL   = "";   // 예: https://xxxx-default-rtdb.asia-southeast1.firebasedatabase.app (끝에 / 없이)

// 설치 위치 (해 높이 계산용, 도 단위)
const double SITE_LAT = 0.0;          // 위도 (북위 +)
const double SITE_LON = 0.0;          // 경도 (동경 +)

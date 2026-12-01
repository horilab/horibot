# 펜던트 화면 리서치

[0048](decisions/0048-pendant-screen.md)의 12에 적은 "만들기 전에 웹으로 확인할 것" 일곱을 2026-12-01에 조사했다.

- 이 문서는 조사한 사실이다. 정하는 것은 0048(2, 5, 7, 8, 9, 12, 13), [0046](decisions/0046-software-foundation.md)의 7, [0047](decisions/0047-controller-service.md)의 10에 있다.
- 출처마다 원문을 읽었으면 "(원문)", 검색 결과의 요약만 봤으면 "(요약)"을 붙였다.
- 판과 올린 날은 2026-12-01에 npm, crates.io, PyPI의 등록 정보를 읽었다.
- 크기와 시간은 어림이다. 만들 때 잰다.

## 1. 안드로이드 크롬의 터치 취소, 화면 켜 두기, 떨림

- 터치 취소(pointercancel)가 확실히 오는 때: 앱 전환과 홈 버튼, 누른 채 화면 방향이 바뀜, 손바닥 거름, touch-action이 맡은 몸짓(스크롤 시작 등), 손가락이 너무 많을 때(이때는 모든 손가락이 취소된다) ([MDN pointercancel](https://developer.mozilla.org/en-US/docs/Web/API/Element/pointercancel_event), 원문).
- 알림 창과 전화는 취소가 온다는 근거를 찾지 못했다.
  - 안드로이드는 알림 창이 열려도 앱을 멈추지 않고 창의 입력 포커스만 가져간다 ([안드로이드 API 문서의 사본](https://learn.microsoft.com/dotnet/api/android.app.activity.onwindowfocuschanged), 요약). 크롬은 앱이 멈출 때(onPause) 페이지에 blur를 낸다 ([크로미엄 리뷰](https://codereview.chromium.org/2779033004), 요약). 그래서 알림 창을 내려도 blur도 visibilitychange도 오지 않을 수 있다.
  - 폰을 쓰는 중에 온 전화는 화면 위에 잠깐 뜨는 알림으로 온다 ([안드로이드 문서](https://developer.android.com/develop/ui/views/notifications/time-sensitive), 요약). 받기 전까지 페이지는 보이는 채로 남는다.
- 터치는 누르는 순간 그 요소가 포인터를 붙잡고, 붙잡힌 동안은 pointerleave가 오지 않는다 ([MDN Pointer events](https://developer.mozilla.org/en-US/docs/Web/API/Pointer_events), 원문). pointerdown에서 붙잡기를 풀거나(releasePointerCapture) pointermove에서 테두리를 직접 재야 손가락이 밖으로 나간 것을 안다.
- 다른 손가락이 이미 닿아 있으면 둘째 손가락의 탭에 click이 오지 않을 수 있다 ([W3C Pointer Events 메일링 리스트](https://lists.w3.org/Archives/Public/public-pointer-events/2019JulSep/0019.html), 원문).
- 길게 누르면 맥락 메뉴가 뜨면서 크롬이 터치를 취소한다 ([W3C webapps 글](https://lists.w3.org/Archives/Public/public-webapps-github/2016Jun/1385.html), 요약). `touch-action: none`, `user-select: none`, `-webkit-touch-callout: none`과 contextmenu 막기로 피한다.
- 화면 좌우 가장자리는 뒤로 가기, 아래는 홈 몸짓 자리이고 웹 페이지가 뺄 수 없다 ([안드로이드 문서](https://developer.android.com/guide/navigation/gesturenav), 요약).
- 화면 켜 두기(Screen Wake Lock): HTTPS에서만 되고 크롬 84부터다. 탭이 숨거나 앱을 바꾸면 저절로 풀리고, 절전 모드나 배터리 부족이면 청이 거절될 수 있다. 다시 보이면 visibilitychange에서 다시 청한다 ([MDN](https://developer.mozilla.org/en-US/docs/Web/API/Screen_Wake_Lock_API), [크롬 문서](https://developer.chrome.com/docs/capabilities/web-apis/wake-lock), 원문).
- 떨림(navigator.vibrate):
  - 사용자가 그 페이지를 한 번 만진 뒤에만 된다 ([MDN](https://developer.mozilla.org/en-US/docs/Web/API/Navigator/vibrate), 원문). 터치는 손가락을 뗄 때 그렇게 인정된다 ([HTML 표준](https://html.spec.whatwg.org/multipage/interaction.html#activation-triggering-input-event), 원문). 그래서 새로 고친 뒤 처음 누른 버튼은 누르는 동안 떨지 못하고, 한 번 뗀 뒤로는 누르고 있는 중에도 떤다.
  - 크롬 안드로이드는 폰이 무음 모드(진동 모드가 아닌)면 떨지 않는다 ([크로미엄 코드](https://chromium.googlesource.com/chromium/src/+/main/services/device/vibration/android/java/src/org/chromium/device/vibration/VibrationManagerAndroid.java), 원문).
  - iOS 사파리는 27.2까지 떨림이 없고, 파이어폭스는 129부터 뺐다 ([caniuse](https://caniuse.com/vibration), 원문).

## 2. 브라우저가 집 랜 연결을 막는 정도

- 크롬의 로컬 네트워크 접근 ([크롬 안내](https://developer.chrome.com/docs/modern-web-guidance/guides/security/local-network-access), 원문):
  - 공개 사이트에서 집 랜(RFC 1918, 링크 로컬, ULA, `.local` 이름)이나 이 기기(루프백)로 갈 때 사용자에게 묻는다. http 페이지는 묻지 않고 거절한다.
  - https 페이지가 사설 주소나 `.local`로 여는 ws://는 허락을 받으면 혼합 콘텐츠로 막지 않는다.
  - 웹소켓까지 묻는 것은 147(2026-04-07)부터이고, 데스크톱과 안드로이드다. WebView는 빠진다 ([출시 의도, 2026-02-20](https://groups.google.com/a/chromium.org/g/blink-dev/c/O6GMKt44Ups), 원문; [크롬 147 베타 글](https://developer.chrome.com/blog/chrome-147-beta), 요약).
- 파이어폭스: 153(2026-07-21)부터 모든 사용자에게 켰고 ([153 릴리스 노트](https://www.firefox.com/en-US/firefox/153.0/releasenotes/), 원문), 154에서 웹소켓까지 넓혔다 ([154 릴리스 노트](https://www.firefox.com/en-US/firefox/154.0/releasenotes/), 요약).
- 사파리: WebKit은 아직 의견을 내지 않았다 ([standards-positions #520](https://github.com/WebKit/standards-positions/issues/520), 요약).
- 그래서 막는 것이 아니라 묻는 것이고, 허용을 누르면 열린다. 집 랜 안의 페이지끼리는 묻지 않고, 사파리와 옛 판과 WebView는 막지 않는다.
- Origin 머리글은 페이지가 바꿀 수 없다. DNS 재바인딩으로 들어와도 Origin은 공격 사이트의 이름이다.

## 3. GLB 줄이기

| 도구 | 판 (올린 날) | 라이선스 | 메모 |
|---|---|---|---|
| gltfpack | 1.3.0 (2026-09-25) | MIT | `-c`는 양자화와 meshopt 압축, `-cc`는 필터까지, `-si R`은 삼각형 줄이기. 재질마다 합치기가 기본이고 Draco는 쓰지 않는다 ([README](https://github.com/zeux/meshoptimizer/blob/master/gltf/README.md), 원문) |
| gltf-transform CLI | 4.5.1 (2026-09-28) | MIT | meshopt와 Draco 둘 다. 스크립트로 세세히 다룰 때 |
| three r187에 든 meshopt 디코더 | meshoptimizer 1.1로 빌드 | MIT | 29,256 B. EXT_meshopt_compression과 KHR_meshopt_compression을 둘 다 푼다 ([GLTFLoader r187](https://cdn.jsdelivr.net/npm/three@0.187.0/examples/jsm/loaders/GLTFLoader.js), 원문) |
| Draco 디코더 | draco3d 1.5.9 (2026-10-16) | Apache-2.0 | wasm 192,420 B와 감싸개 58,456 B ([jsDelivr](https://data.jsdelivr.com/v1/packages/npm/three@0.187.0?structure=flat), 원문) |

- meshopt는 Draco보다 푸는 것이 "상당히 빠르다"고, gzip을 한 번 더 거쳐야 제 크기가 된다 ([gltf-transform 문서](https://gltf-transform.dev/modules/extensions/classes/EXTMeshoptCompression), 원문).
- EXT_meshopt_compression은 Khronos가 승인한 확장이고, KHR 쪽은 아직 제안이다 (요약).
- drei의 useGLTF는 three가 아니라 three-stdlib 2.36.1(2025-11)의 로더를 쓰고, 기본으로 Draco 디코더를 구글 CDN에서 받게 되어 있다 ([drei 코드](https://github.com/pmndrs/drei/blob/master/src/core/Gltf.tsx), 원문). three-stdlib이 KHR을 푸는지는 확인하지 못했다.
- 크기는 재지 않았다. 나사와 속 부품을 빼고 삼각형 10만 개로 줄여 `-cc`와 gzip을 거치면 1 MB 안쪽으로 어림한다.

## 4. axum에서 화면 파일과 HTTPS

| 크레이트 | 판 (올린 날) | 라이선스 |
|---|---|---|
| tower-http | 0.7.1 (2026-08-31) | MIT |
| tokio-rustls | 0.26.6 (2026-09-28). 기본 암호는 aws-lc-rs | MIT 또는 Apache-2.0 |
| rustls | 0.23.46 (2026-10-14). 0.24는 아직 개발 판 | Apache-2.0, ISC, MIT 가운데 하나 |
| aws-lc-rs | 1.19.0 (2026-10-28), aws-lc-sys 0.47.0 | ISC AND (Apache-2.0 OR ISC) |
| ring | 0.17.14 (2025-03-11) | Apache-2.0 AND ISC |
| axum-server | 0.9.2 (2026-11-11). 0.9.0은 11-06, 0.9.1은 회수됐다 | MIT |

- tower-http의 ServeDir과 ServeFile은 0.7.0부터 강한 ETag를 내고, 미리 눌러 둔 파일에 `Vary`를 붙인다 ([변경 기록](https://github.com/tower-rs/tower-http/blob/main/tower-http/CHANGELOG.md), 원문). axum 0.8.9는 tower-http를 문서용 기능에서만 끌어와 0.7과 겹치지 않는다 (crates.io, 원문). 순수 Rust다.
- rustls, tokio-rustls, axum-server의 기본 암호가 aws-lc-rs라, ring을 쓰려면 기본 기능을 모두 꺼야 둘이 같이 빌드되지 않는다. 둘 다 켜졌을 때의 동작은 문서에서 찾지 못했다.
- aws-lc-sys는 CMake와 bindgen 없이 C 컴파일러만 있으면 된다 ([aws-lc-rs 요구 사항](https://aws.github.io/aws-lc-rs/requirements/linux.html), 원문. rustls 문서의 "cmake 필요"는 옛 문장이다).
- ring은 rustls 팀이 보안 수리만 한다 ([RUSTSEC-2025-0007](https://rustsec.org/advisories/RUSTSEC-2025-0007), 요약).
- axum의 [low-level-rustls 예제](https://github.com/tokio-rs/axum/blob/main/examples/low-level-rustls/src/main.rs)(원문)에는 상대 주소와 TLS 연결 맺기의 시간 제한이 없다. axum은 `TcpListener`에만 상대 주소를 이어 주어 ([docs.rs Connected](https://docs.rs/axum/0.8.9/axum/extract/connect_info/trait.Connected.html), 원문), 직접 짠 받는 쪽에는 `Connected`를 구현해야 한다.
- PEM 파일은 rustls-pki-types 1.16의 `PemObject`로 읽는다 (원문).
- tokio-tungstenite 0.29가 wss로 붙으려면 rustls 기능이 들고, 이 크레이트는 rustls의 기본 기능을 꺼 두어 암호는 쓰는 쪽이 정한다 (원문).
- Let's Encrypt의 기본 인증서가 2027-02-10부터 64일, 2028-02-16부터 45일로 짧아진다 ([Let's Encrypt 발표](https://letsencrypt.org/2025/12/02/from-90-to-45), 요약).

## 5. 카메라 파이의 JPEG

| 라이브러리 | 판 (올린 날) | 라이선스 | 파이(arm64) |
|---|---|---|---|
| simplejpeg | 1.10.1 (2026-11-20) | MIT | cp310 ~ cp315의 manylinux_2_28 휠에 libjpeg-turbo가 들어 있다 ([PyPI](https://pypi.org/project/simplejpeg/1.10.1/), 원문) |
| PyTurboJPEG | 2.6.1 (2026-10-24) | MIT | 순수 Python이고 시스템 libjpeg-turbo 3.0 이상이 드는데, Ubuntu 26.04는 2.1.5다 ([packages.ubuntu.com](https://packages.ubuntu.com/search?keywords=libturbojpeg), 원문) |
| Pillow | 13.0.0 (2026-10-16) | MIT-CMU | cp312, cp313 휠이 있다. YUYV를 바로 받지 못한다 |
| Pillow-SIMD | 12.1.1.post0 | | 휠이 없다 (소스만) |

- simplejpeg의 `encode_jpeg_yuv_planes`는 Y, U, V 평면(4:2:2 포함)을 그대로 받는다. 라즈베리파이 공식 picamera2도 소프트웨어 JPEG에 simplejpeg를 쓴다 ([picamera2 코드](https://github.com/raspberrypi/picamera2/blob/main/picamera2/encoders/jpeg_encoder.py), 원문).
- 속도는 재지 않았다. 파이 4에서 JPEG를 푸는 속도 약 50 MP/s([OpenBenchmarking](https://openbenchmarking.org/result/2008035-NE-2007307NE54), 요약)로 어림하면, 640 × 480 한 장을 누르는 데 5 ~ 10 ms이고 초당 10장이면 코어 하나의 5 ~ 10 %다.

## 6. 출입구 후보

| 후보 | 웹소켓 | 조용한 연결을 끊는 기본값 | 로그인 맡기기 |
|---|---|---|---|
| DSM 역방향 프록시 | 사용자 머리글에 Upgrade와 Connection을 더해야 한다 (요약) | 만들어진 설정에 60초 (요약, 공식 문서는 못 찾았다) | 없음 |
| nginx | Upgrade와 Connection을 직접 넘긴다 | 위쪽이 60초 동안 아무것도 보내지 않으면 닫는다. 핑으로 풀린다 ([nginx 문서](https://nginx.org/en/docs/http/websocket.html), 원문) | auth_request |
| Caddy 2.11.9 (2026-11-05, Apache-2.0) | 설정 없이 된다 | 없다. `stream_timeout`으로 연결 수명을 자를 수 있고, 설정을 다시 읽으면 웹소켓을 닫는다 ([Caddy 문서](https://caddyserver.com/docs/caddyfile/directives/reverse_proxy), 원문) | forward_auth |
| Traefik v3.8 | 설정 없이 된다 | 요청 읽기 60초, 쉬는 연결 180초 ([Traefik 문서](https://doc.traefik.io/traefik/reference/install-configuration/entrypoints/), 원문). 열린 웹소켓을 자르는지는 보고가 엇갈린다 | forwardAuth |

- 로그인을 맡기는 방식(forward_auth 등)은 웹소켓을 여는 요청에서만 로그인을 본다. 연 뒤에 로그인이 만료되어도 열린 연결은 그대로다 ([Traefik 포럼](https://community.traefik.io/t/websocket-messages-are-not-routed-through-forward-auth/20660), 요약).
- DSM의 nginx가 80과 443을 쥐고 놓지 않는다 ([Traefik 포럼](https://community.traefik.io/t/synology-dsm-7-free-port-80-443/11296), 요약). 출입구 컨테이너는 다른 포트로 받아야 한다.
- 로그인 프로그램:
  - Authelia 4.39.28 (2026-09-17, Apache-2.0): 4.39부터 패스키로 비밀번호 없이 로그인하고 ([FAQ](https://www.authelia.com/overview/authentication/security-key/), 요약), TOTP도 된다. 기기를 등록할 때 한 번만 쓰는 코드(5분, 8자)를 거친다 ([elevated session](https://www.authelia.com/configuration/identity-validation/elevated-session/), 원문). 알림을 파일로 하면 코드가 NAS 안 파일에 써지는데, 문서는 파일 알림을 시험용이라고 한다 ([file notifier](https://www.authelia.com/configuration/notifications/file/), 원문).
  - Pocket ID (BSD-2): 패스키만 되고 OTP가 없다 (원문).
  - Authentik은 보지 않았다.
- 도커의 기본 브리지는 나가는 연결의 주소를 NAS 주소로 바꾼다 ([도커 문서](https://docs.docker.com/engine/network/drivers/bridge/), 요약). macvlan으로 컨테이너에 따로 주소를 주면 그 주소가 된다.

## 7. 프런트 도구의 판

| 쓰임 | 판 (올린 날) | 라이선스 | 맞물림 |
|---|---|---|---|
| TypeScript | 6.0.3 (2026-04-16) | Apache-2.0 | 7.0.2(2026-07-08)는 도구가 쓸 API가 없어 typescript-eslint가 받지 않는다 (요구 범위가 6.1 미만). 마이크로소프트도 도구용으로 6.0을 두라고 한다 ([TypeScript 7.0 발표](https://devblogs.microsoft.com/typescript/announcing-typescript-7-0/), 원문) |
| eslint, @eslint/js | 10.15.0 (11-13. 10.16.0은 11-27), 10.0.1 | MIT | 설정을 TS로 쓰면 jiti가 든다 |
| typescript-eslint | 8.74.0 (11-23) | MIT | eslint ^10 |
| eslint-plugin-import-x | 4.18.1 (11-09) | MIT | eslint ^10. 경로 풀기는 eslint-import-resolver-typescript 4.4.5 (ISC). eslint-plugin-import 2.32.0은 ESLint 9까지만 받는다 |
| eslint-plugin-react-hooks, eslint-plugin-react-refresh | 7.1.1, 0.5.8 | MIT | eslint ^10 |
| vitest | 5.1.1 (11-18. 5.1.2는 11-25) | MIT | vite ^8, Node ^22.12 |
| @testing-library/react, dom, user-event | 16.3.3, 10.4.2, 14.6.13 | MIT | React 19 |
| jsdom | 31.0.1 (11-13) | MIT | Node 22.22.2 이상. happy-dom 21.0.4는 Node 20 이상 |
| @react-three/test-renderer | 9.1.1 | MIT | R3F 9. WebGL 없이 3D 조각을 시험한다 |
| @vitejs/plugin-react, @tailwindcss/vite | 6.3.0, 4.3.5 | MIT | vite 8 |
| shadcn (CLI) | 4.23.1 | MIT | |
| pnpm | 12.25.1 (11-29). 12.0.0은 08-26 | MIT | |

- 0046의 7에 적힌 판은 지금 최신과 같다: React 19.3.1, R3F 9.8.2(React 19.4 미만만 받는다), drei 10.7.9, three 0.187.0, zustand 5.1.0, json-schema-to-typescript 16.0.0. Vite는 8.4.0이 2026-11-26에 나왔고 그 앞은 8.3.8이다.
- ESLint의 no-restricted-globals, no-restricted-syntax, no-restricted-properties 규칙은 주석에 걸리지 않고 `globalThis.fetch` 같은 우회도 잡는다. import-x의 no-extraneous-dependencies는 꾸러미의 `package.json`에 없는 것을 가져오면 걸린다.

## 확인하지 못한 것

- 안드로이드에서 알림 창을 내리거나 전화가 울릴 때 누르던 터치가 취소되는지, 제조사마다 다른지 (집에서 본다, 0048의 12).
- 안드로이드의 "진동 끔" 설정이 크롬의 떨림을 막는지 (코드는 무음 모드만 본다).
- 파이 4에서 JPEG 한 장을 누르는 시간, GLB의 마지막 크기 (만들 때 잰다).
- Traefik이 열린 웹소켓을 60초에 자르는지, DSM 역방향 프록시의 시간 기본값을 적은 공식 문서.
- 파이어폭스 안드로이드의 집 랜 보호, 크롬 147 릴리스 노트의 원문, KHR_meshopt_compression이 승인됐는지, three-stdlib이 KHR을 푸는지.
- rustls에서 ring과 aws-lc-rs가 둘 다 켜졌을 때의 동작.

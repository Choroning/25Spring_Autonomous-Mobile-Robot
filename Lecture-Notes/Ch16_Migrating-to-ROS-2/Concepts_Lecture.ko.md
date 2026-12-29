# 16장 — ROS 2로의 이전

[레포지토리 안내](../../README.ko.md) | [English](Concepts_Lecture.md) | [한국어](Concepts_Lecture.ko.md)

> **최종 수정일:** 2026-12-29

> **학습 목표:**
> 1. ROS 1의 지원 종료와 ROS 2의 설계 목표로 ROS 2로 옮겨야 하는 이유를 설명하고, 지원 기간과 Ubuntu 버전으로 배포판을 고를 수 있다
> 2. 마스터 없이 DDS의 탐색과 `ROS_DOMAIN_ID`로 노드가 연결되는 과정을 ROS 1의 마스터 방식과 비교하여 설명할 수 있다
> 3. QoS 정책의 뜻과 요청과 제공의 호환 규칙으로 퍼블리셔와 서브스크라이버가 연결되는지 판정할 수 있다
> 4. catkin 패키지와 roscpp 노드를 colcon, ament_cmake, rclcpp로 옮겨 쓰고, 실행기와 콜백 그룹으로 주기가 다른 콜백을 구성할 수 있다
> 5. 매개변수, launch 파일, `ros2` 명령행 도구를 ROS 1의 대응 기능과 짝지어 쓸 수 있다
> 6. 현재 Autoware의 구성 요소를 Autoware.ai의 노드와 대응시켜 설명할 수 있다

---

## 목차

- [1. ROS 2가 필요한 이유](#1-ros-2가-필요한-이유)
  - [1.1 ROS 1의 지원 종료](#11-ros-1의-지원-종료)
  - [1.2 ROS 2의 설계 목표](#12-ros-2의-설계-목표)
  - [1.3 바뀌는 것과 그대로인 것](#13-바뀌는-것과-그대로인-것)
- [2. 배포판과 지원 기간](#2-배포판과-지원-기간)
  - [2.1 배포판의 지원 정책](#21-배포판의-지원-정책)
  - [2.2 배포판 고르기](#22-배포판-고르기)
- [3. 마스터 없는 통신 구조](#3-마스터-없는-통신-구조)
  - [3.1 DDS와 RMW 계층](#31-dds와-rmw-계층)
  - [3.2 탐색: 마스터 없이 서로를 찾는 방법](#32-탐색-마스터-없이-서로를-찾는-방법)
  - [3.3 ROS_DOMAIN_ID와 포트](#33-ros_domain_id와-포트)
  - [3.4 ROS 2 데몬](#34-ros-2-데몬)
- [4. QoS: 통신 품질의 설정](#4-qos-통신-품질의-설정)
  - [4.1 QoS 정책](#41-qos-정책)
  - [4.2 기본 프로필](#42-기본-프로필)
  - [4.3 요청과 제공의 호환 규칙](#43-요청과-제공의-호환-규칙)
  - [4.4 예제: 연결되지 않는 토픽 찾기](#44-예제-연결되지-않는-토픽-찾기)
- [5. 작업 공간과 빌드](#5-작업-공간과-빌드)
  - [5.1 colcon과 ament](#51-colcon과-ament)
  - [5.2 언더레이와 오버레이](#52-언더레이와-오버레이)
  - [5.3 package.xml과 CMakeLists.txt](#53-packagexml과-cmakeliststxt)
  - [5.4 catkin 명령과의 대응](#54-catkin-명령과의-대응)
- [6. rclcpp로 다시 쓴 노드](#6-rclcpp로-다시-쓴-노드)
  - [6.1 퍼블리셔 hello_dsc](#61-퍼블리셔-hello_dsc)
  - [6.2 hello_dsc의 줄 단위 분석](#62-hello_dsc의-줄-단위-분석)
  - [6.3 서브스크라이버 controller](#63-서브스크라이버-controller)
  - [6.4 roscpp와 rclcpp의 대응](#64-roscpp와-rclcpp의-대응)
  - [6.5 빌드와 실행](#65-빌드와-실행)
- [7. 실행기와 콜백 그룹](#7-실행기와-콜백-그룹)
  - [7.1 실행기](#71-실행기)
  - [7.2 콜백 그룹](#72-콜백-그룹)
  - [7.3 예제: 주기가 다른 두 타이머](#73-예제-주기가-다른-두-타이머)
- [8. 매개변수와 launch](#8-매개변수와-launch)
  - [8.1 노드마다 선언하는 매개변수](#81-노드마다-선언하는-매개변수)
  - [8.2 launch 파일](#82-launch-파일)
- [9. 명령행 도구와 시각화 도구](#9-명령행-도구와-시각화-도구)
  - [9.1 ros2 명령](#91-ros2-명령)
  - [9.2 rosbag2](#92-rosbag2)
  - [9.3 tf2, RViz2, rqt](#93-tf2-rviz2-rqt)
- [10. 현재의 Autoware](#10-현재의-autoware)
  - [10.1 Autoware Core와 Universe](#101-autoware-core와-universe)
  - [10.2 버전과 설치 환경](#102-버전과-설치-환경)
  - [10.3 구성 요소와 Autoware.ai 노드의 대응](#103-구성-요소와-autowareai-노드의-대응)
  - [10.4 계획 시뮬레이터](#104-계획-시뮬레이터)
- [개념 적용](#개념-적용)
- [요약](#요약)
- [점검 문제](#점검-문제)
- [참고 문헌](#참고-문헌)

---

<br>

## 1. ROS 2가 필요한 이유

### 1.1 ROS 1의 지원 종료

1주차 2.6절에서 본 것처럼 ROS 1의 마지막 배포판 Noetic은 2025년 5월 31일에 지원이 끝났고, 이 과목이 쓴 Melodic과 Ubuntu 18.04(4주차 3절)는 그보다 먼저 지원이 끝났다. 지원이 끝난 배포판에는 보안 패치와 버그 수정이 더 나오지 않고, 새 Ubuntu 버전용 바이너리 패키지도 만들어지지 않는다. 그래서 새로 시작하는 로봇 소프트웨어는 ROS 2 위에서 만든다. Autoware도 같은 길을 걸어, ROS 1 기반의 Autoware.ai는 2022년 말에 지원을 마치고 ROS 2 기반의 Autoware Core와 Universe로 개발이 옮겨졌다(2주차 1절, 이 장의 10절).

이 장은 5\~7주차에서 만든 노드와 4주차, 6주차에서 쓴 도구를 ROS 2로 하나씩 옮기며 무엇이 바뀌는지 정리한다. 노드, 토픽, 메시지라는 개념은 그대로이므로, 앞 단원에서 익힌 내용 위에 바뀐 부분만 더하면 된다.

### 1.2 ROS 2의 설계 목표

ROS 1은 고성능 컴퓨터를 실은 연구용 로봇 한 대를, 연결 상태가 좋은 네트워크에서, 실시간 요구 없이 쓰는 상황을 전제로 만들어졌다 [1]. 로봇이 쓰이는 곳이 넓어지면서 ROS 1이 잘 맞지 않는 다음 상황이 중요해졌다 [1].

- **여러 로봇의 팀:** 로봇 여러 대가 하나의 시스템으로 함께 움직인다.
- **작은 임베디드 플랫폼:** 마이크로컨트롤러처럼 자원이 적은 컴퓨터도 ROS 시스템에 참여한다.
- **실시간 시스템:** 프로세스 사이와 컴퓨터 사이의 통신을 거치는 실시간 제어를 지원한다.
- **이상적이지 않은 네트워크:** 무선 연결처럼 손실이 있거나 품질이 떨어지는 네트워크에서도 할 수 있는 만큼 동작한다.
- **제품 환경:** 연구실의 시연을 넘어 실제 제품에 쓸 수 있어야 한다.
- **정해진 구성 방식:** 큰 시스템을 만들고 구성하는 방식을 정해 두어 개발자마다 다르게 만들지 않게 한다.

이 목표를 이루려고 ROS 2는 통신 계층을 직접 만들지 않고 산업 표준인 DDS를 가져다 쓴다(3절). 또한 ROS 1과 호환되지 않는 API 변경이 필요했으므로, ROS 1을 고치는 대신 별도의 프로젝트로 새로 만들고 그동안 ROS 1은 안정된 상태로 유지했다 [1].

> **참고:** **통신 보안.** ROS 2는 DDS 보안 명세의 플러그인을 이용해 노드 사이 통신의 암호화, 데이터를 보내는 참여자의 인증, 무결성 확인, 도메인 단위의 접근 제어를 제공한다 [2]. 보안 정책 하나를 담는 단위를 **보안 enclave(security enclave)** 라 하며, enclave는 정체성을 나타내는 인증서와 개인 키, 권한을 정한 문서 등 여섯 개의 파일로 이루어진다 [2]. 이 파일은 `ros2 security` 명령으로 만든다.

### 1.3 바뀌는 것과 그대로인 것

노드, 토픽, 메시지, 서비스, 매개변수, 패키지라는 개념(1주차 2.2절)은 ROS 2에서도 그대로이다. 바뀌는 것은 그 개념을 구현하는 방법과 도구이다.

| 영역 | ROS 1 (이 과목) | ROS 2 | 이 장 |
|:-----|:-----|:-----|:-----|
| 노드를 찾는 방법 | 마스터(`roscore`)에 등록하고 조회한다 | DDS의 분산 탐색, 마스터가 없다 | 3절 |
| 통신 프로토콜 | XMLRPC, TCPROS | DDS (RTPS, UDP) | 3절 |
| 통신 품질 설정 | 큐 크기, 래치 | QoS 정책 | 4절 |
| 빌드 | catkin (`catkin_make`) | colcon과 ament | 5절 |
| C++ API | roscpp | rclcpp | 6절 |
| 콜백 처리 | `ros::spin`, 멀티스레드 스피너 | 실행기와 콜백 그룹 | 7절 |
| 매개변수 | 마스터 안의 매개변수 서버 | 노드마다 선언한다 | 8절 |
| launch 파일 | XML | Python, XML, YAML | 8절 |
| 명령행 도구 | `rosnode`, `rostopic` 등 여러 명령 | `ros2` 명령 하나의 하위 명령 | 9절 |
| Autoware | Autoware.ai | Autoware Core와 Universe | 10절 |

*표 1. ROS 1과 ROS 2에서 바뀌는 영역*

---

<br>

## 2. 배포판과 지원 기간

### 2.1 배포판의 지원 정책

ROS 2 배포판은 해마다 5월 23일(세계 거북이의 날) 무렵에 하나씩 나온다 [3]. REP 2000에 따르면 짝수 해에 나오는 배포판은 **장기 지원(LTS, long-term support)** 배포판으로, 한 달 앞서 나온 Ubuntu LTS의 표준 지원 기간에 맞추어 약 5년(출시 후 4년 11개월) 동안 지원된다. 홀수 해에 나오는 배포판은 앞선 LTS 배포판과 같은 Ubuntu를 대상으로 하며 1.5년만 지원되고, 다음 LTS 배포판과 6개월이 겹쳐 옮겨 갈 시간을 준다 [4]. 배포판 하나는 Ubuntu LTS 버전 하나만 1등급(Tier 1)으로 완전히 지원한다 [4]. 짝수 해의 배포판을 Ubuntu LTS와 짝지어 5년 동안 지원하는 생각은 ROS 1의 LTS 규칙(1주차 2.6절)과 같다.

| 배포판 | 종류 | 출시 | 지원 종료 | 1등급 Ubuntu |
|:-----|:-----|:-----|:-----|:-----|
| Lyrical Luth | LTS | 2026-05-22 | 2031년 5월 | 26.04 Resolute |
| Kilted Kaiju | 비LTS | 2025-05-23 | 2026-11-30 (종료) | 24.04 Noble |
| Jazzy Jalisco | LTS | 2024-05-23 | 2029년 5월 | 24.04 Noble |
| Iron Irwini | 비LTS | 2023-05-23 | 2024-12-04 (종료) | 22.04 Jammy |
| Humble Hawksbill | LTS | 2022-05-23 | 2027년 5월 | 22.04 Jammy |
| Rolling Ridley | 개발용 | 2020년 6월부터 계속 갱신 | 해당 없음 | 해당 없음 |

*표 2. ROS 2의 최근 배포판과 지원 기간 (2026년 12월 기준)*

표 2의 날짜는 ROS 2 문서의 배포판 목록 [3], Ubuntu 버전은 REP 2000 [4]과 Lyrical의 지원 플랫폼 문서 [5]를 따른 것이다. Lyrical은 열두 번째 ROS 2 배포판이며 2031년 5월까지 지원된다 [6]. 다음 배포판인 Makoa Mata-mata는 2027년 5월에 나와 2028년 12월까지 지원될 예정이다 [3].

> **용어 정의:** **Rolling 배포판(Rolling distribution)** 은 다음 안정 배포판을 준비하는 공간이자 가장 최근의 개발 릴리스를 모은 개발용 배포판이다. 이름처럼 계속 갱신되며 깨지는 변경(breaking change)이 그 자리에서 들어올 수 있다 [3].

### 2.2 배포판 고르기

ROS 2 배포판은 다음 순서로 고른다.

1. **Ubuntu 버전과의 짝:** 바이너리 패키지는 1등급 플랫폼을 기준으로 만들어지므로, 쓰려는 Ubuntu LTS에 맞는 배포판을 고른다. Ubuntu 22.04면 Humble, 24.04면 Jazzy, 26.04면 Lyrical이다.
2. **남은 지원 기간:** 새 프로젝트는 지원 기간이 많이 남은 최신 LTS를 고른다. ROS 2 문서도 대부분의 사용자에게 Rolling 대신 최신 안정 배포판을 권한다 [3]. 2026년 12월 기준으로 Kilted는 이미 지원이 끝났고 Humble은 2027년 5월에 끝난다.
3. **쓸 소프트웨어의 요구:** 1주차 2.6절에서 Autoware.ai가 Melodic을 요구해 배포판이 정해졌듯이, 큰 소프트웨어는 지원하는 배포판이 정해져 있다. Autoware의 설치 문서는 Autoware 2.0.0이 Ubuntu 22.04의 Humble과 Ubuntu 24.04의 Jazzy를 공식 지원한다고 밝히며 [7], 그다음 릴리스인 2.1.0도 Docker 이미지를 Humble과 Jazzy용으로 만든다 [8]. 2026년 12월 현재 최신 릴리스는 패치 릴리스 2.1.1이다 [9].
4. **배포판을 섞지 않기:** 서로 다른 배포판으로 빌드한 노드 사이의 통신은 보장되지 않는다. 동작할 수도 있지만 지원되지 않으므로 기대지 않는다. 같은 배포판이라도 DDS 구현이 다른 노드 사이의 통신은 보장되지 않는다 [3].

> **핵심:** Autoware를 쓰는 시스템을 2026년 12월에 새로 만든다면, Autoware 2.0.0이 공식 지원하고 2.1.0이 이미지를 만드는 두 조합 가운데 지원 기간이 더 긴 Ubuntu 24.04와 Jazzy(2029년 5월까지)가 알맞다. Lyrical은 지원 기간이 가장 길지만 2.0.0의 지원 목록에도, 2.1.0의 이미지 대상에도 없다.

---

<br>

## 3. 마스터 없는 통신 구조

### 3.1 DDS와 RMW 계층

ROS 1은 마스터와 XMLRPC, TCPROS라는 자체 통신 체계를 썼다(1주차 3.2절). ROS 2는 탐색, 직렬화, 전송을 DDS와 그 통신 프로토콜 RTPS에 맡긴다 [10].

> **용어 정의:** **DDS(Data Distribution Service)** 는 OMG(Object Management Group)가 정한 발행과 구독 방식의 미들웨어 산업 표준이다. 여러 업체가 구현을 내놓고 있으며, 중앙 서버 없이 참여자끼리 서로를 찾는 분산 탐색과 전송 품질을 고르는 QoS 설정을 제공한다 [10].

> **용어 정의:** **RTPS(Real-Time Publish-Subscribe)** 는 DDS 구현들이 네트워크로 통신할 때 쓰는 와이어 프로토콜이다. DDSI-RTPS라고도 한다 [10].

> **용어 정의:** **RMW(ROS middleware interface)** 는 ROS 2의 상위 계층이 쓰는 추상 미들웨어 인터페이스이다. DDS 구현마다 이 인터페이스를 구현한 `rmw` 패키지가 있어, 상위 계층의 코드를 바꾸지 않고 DDS 구현을 바꿀 수 있다 [10].

```mermaid
flowchart TB
    A["사용자 코드 (노드)"]
    B["클라이언트 라이브러리<br>rclcpp (C++), rclpy (Python)"]
    C["rcl (공통 기능, C 언어)"]
    D["rmw 인터페이스"]
    E["DDS 구현<br>Fast DDS, Cyclone DDS, Connext DDS"]
    F["RTPS 프로토콜, UDP"]
    A --> B --> C --> D --> E --> F
```

*그림 1. ROS 2의 통신 계층 구조*

그림 1의 위에서부터 읽는다. 노드는 C++이면 rclcpp, Python이면 rclpy를 쓴다. 두 클라이언트 라이브러리는 언어와 상관없는 공통 기능(이름 공간 처리 등)을 C 언어 라이브러리 `rcl`에서 가져다 쓰므로, 언어가 달라도 동작이 같다 [11]. `rcl` 아래의 `rmw` 인터페이스가 실제 DDS 구현을 감싼다. 지원되는 구현은 eProsima의 Fast DDS(`rmw_fastrtps_cpp`), Eclipse의 Cyclone DDS(`rmw_cyclonedds_cpp`), RTI의 Connext DDS(`rmw_connextdds`), GurumNetworks의 GurumDDS(`rmw_gurumdds_cpp`)이고, 기본값은 바이너리 패키지와 함께 배포되는 Fast DDS이다 [10].

쓸 구현은 환경 변수 `RMW_IMPLEMENTATION`으로 고른다 [12].

```bash
# run the talker demo with Connext DDS instead of the default
RMW_IMPLEMENTATION=rmw_connextdds ros2 run demo_nodes_cpp talker
```

### 3.2 탐색: 마스터 없이 서로를 찾는 방법

ROS 1에서는 노드가 마스터에 자신의 정보를 등록하고, 마스터가 퍼블리셔의 주소를 서브스크라이버에게 알려 주어야 연결이 시작되었다(1주차 3.3절의 여덟 단계). ROS 2에서는 이 일을 노드들이 나누어 맡으며, 이 과정을 **탐색(discovery)** 이라 한다. 탐색은 다음과 같이 진행된다 [13].

1. 노드가 시작되면 같은 ROS 도메인(환경 변수 `ROS_DOMAIN_ID`로 정한다)에 있는 네트워크의 다른 노드들에게 자신이 있다고 알린다.
2. 알림을 받은 노드들은 자신에 대한 정보로 응답하여, 필요한 연결을 맺고 통신할 수 있게 한다.
3. 노드는 주기적으로 자신이 있음을 다시 알린다. 그래서 처음 탐색이 끝난 뒤에 새로 나타난 노드와도 연결을 맺을 수 있다.
4. 노드는 종료될 때 다른 노드들에게 종료를 알린다.

노드는 QoS 설정이 호환되는 노드하고만 연결을 맺는다 [13]. QoS는 4절에서 다룬다.

```mermaid
sequenceDiagram
    participant T as talker (도메인 0)
    participant L as listener (도메인 0)
    Note over T,L: 같은 네트워크, 같은 ROS_DOMAIN_ID
    T->>L: 1. 시작 알림
    L->>T: 2. 응답: 자신의 정보 (구독하는 토픽, 형식, QoS)
    Note over T,L: 토픽 이름과 형식이 같고 QoS가 호환되면 연결
    T->>L: 데이터 전송 (RTPS)
    T-->>L: 3. 주기적인 재알림
    T-->>L: 4. 종료 알림
```

*그림 2. 마스터 없이 두 노드가 서로를 찾는 탐색 과정*

| 항목 | ROS 1 (1주차 3.3절) | ROS 2 |
|:-----|:-----|:-----|
| 연결 정보를 가진 곳 | 마스터 하나 | 각 노드 (분산) |
| 먼저 실행해야 하는 것 | `roscore` | 없다 |
| 서로를 찾는 방법 | 마스터에 등록(`registerPublisher`, `registerSubscriber`)하고 마스터의 알림(`publisherUpdate`)을 받는다 | 같은 도메인의 노드끼리 알리고 응답한다 |
| 연결 조건 | 토픽 이름과 메시지 형식이 같다 | 토픽 이름과 형식이 같고 QoS가 호환된다 |
| 데이터 전송 | 노드끼리 TCPROS로 직접 | 노드끼리 DDS(RTPS)로 직접 |
| 중심 노드가 멈출 때 | 마스터가 멈추면 새 연결을 맺을 수 없다 | 멈출 중심이 없다 |

*표 3. ROS 1의 마스터 방식과 ROS 2의 분산 탐색 비교*

두 방식 모두 연결이 맺어진 뒤의 데이터는 노드끼리 직접 주고받는다. 다른 점은 연결을 맺기 전의 단계이다. ROS 1에서 노드가 시작할 때 `roscore`가 없으면 노드는 마스터를 기다리며 멈추지만, ROS 2에는 기다릴 대상이 없으므로 노드를 어떤 순서로 실행해도 된다.

### 3.3 ROS_DOMAIN_ID와 포트

4주차 5절에서는 여러 PC를 하나의 ROS 시스템으로 묶으려고 모든 PC의 `ROS_MASTER_URI`를 같은 마스터의 주소로 맞추고, `ROS_HOSTNAME`에 각 PC 자신의 주소를 적었다. ROS 2에서는 같은 네트워크에 있고 같은 도메인 ID를 쓰는 노드들이 3.2절의 탐색으로 자동으로 연결된다. 그래서 할 일이 반대가 된다. 묶는 설정이 필요한 것이 아니라, 같은 네트워크를 쓰면서 서로 섞이면 안 되는 시스템(예: 같은 실험실의 두 로봇 팀)에 서로 다른 도메인 ID를 주어 나눈다.

> **용어 정의:** **ROS_DOMAIN_ID** 는 ROS 2 노드가 속할 도메인을 정하는 환경 변수이다. 같은 도메인 ID를 가진 노드끼리만 서로를 찾고 통신하며, 정하지 않으면 도메인 0을 쓴다 [14].

| 항목 | ROS 1: `ROS_MASTER_URI`, `ROS_HOSTNAME` | ROS 2: `ROS_DOMAIN_ID` |
|:-----|:-----|:-----|
| 값 | 마스터의 주소(`http://<IP>:11311`), 자신의 주소 | 정수 (Linux에서 안전한 값은 0\~101) |
| 하는 일 | 마스터를 찾고, 다른 노드가 접속할 주소를 알린다 | 탐색과 통신에 쓸 UDP 포트를 정한다 |
| 여러 PC를 묶을 때 | 모든 PC가 같은 마스터를 가리킨다 | 모든 PC가 같은 도메인 ID를 쓴다 (기본값이면 설정이 필요 없다) |
| 시스템을 나눌 때 | 마스터를 따로 띄운다 | 도메인 ID를 다르게 준다 |

*표 4. ROS 1의 네트워크 설정과 ROS_DOMAIN_ID의 비교*

```bash
# put both terminals (or PCs) in domain 7
export ROS_DOMAIN_ID=7
ros2 run demo_nodes_cpp talker
```

도메인 ID는 DDS가 탐색과 통신에 쓸 UDP 포트 번호를 계산하는 데 쓰인다 [14]. UDP 포트 번호는 16비트 부호 없는 정수이므로 65535를 넘을 수 없고, 운영체제가 임시로 나누어 주는 임시 포트(ephemeral port) 범위와 겹치지 않아야 다른 네트워크 서비스와 충돌하지 않는다. Linux의 기본 임시 포트 범위는 32768\~60999이므로 안전한 도메인 ID는 0\~101과 215\~232이다 [14].

문서가 드는 포트의 예에서 규칙을 읽을 수 있다 [14]. 도메인 1은 멀티캐스트에 포트 7650과 7651을, 도메인 2는 7900과 7901을 쓴다. 도메인이 하나 늘 때마다 포트가 250씩 늘어나므로 도메인 $d$의 멀티캐스트 포트는 $7400 + 250d$와 그다음 번호이다. 한 컴퓨터에서 ROS 2 프로세스 하나는 DDS **참여자(participant)** 하나가 되고, 참여자마다 유니캐스트 포트 두 개를 쓴다. 도메인 1의 첫 프로세스(0번 참여자)는 7660과 7661을, 120번째 프로세스(119번 참여자)는 7898과 7899를 쓴다. 곧 도메인 $d$의 $p$번 참여자는 $7410 + 250d + 2p$와 그다음 번호를 쓴다.

| 도메인 $d$ | 멀티캐스트 포트 | 0번 참여자의 유니캐스트 포트 | 119번 참여자의 유니캐스트 포트 |
|:-----|:-----|:-----|:-----|
| 0 | 7400, 7401 | 7410, 7411 | 7648, 7649 |
| 1 | 7650, 7651 | 7660, 7661 | 7898, 7899 |
| 2 | 7900, 7901 | 7910, 7911 | 8148, 8149 |

*표 5. 도메인 ID와 참여자 번호에 따른 UDP 포트*

표 5의 도메인 1 행은 문서의 값이고, 다른 행은 같은 규칙으로 계산한 값이다. 도메인 1의 121번째 프로세스(120번 참여자)는 $7410 + 250 + 240 = 7900$을 쓰게 되어 도메인 2의 멀티캐스트 포트와 겹친다. 그래서 한 컴퓨터에서 ROS 2 프로세스를 120개보다 많이 실행하면 다른 도메인의 포트나 임시 포트 범위로 넘칠 수 있다 [14].

> **[컴퓨터네트워크]** UDP는 연결을 맺지 않고 데이터그램을 보내는 전송 계층 프로토콜이며, 포트 번호로 한 컴퓨터 안의 받을 프로세스를 가린다. 멀티캐스트는 하나의 데이터그램을 그룹 주소에 가입한 여러 수신자에게 한 번에 보내는 방식이다. 표 5처럼 DDS는 도메인마다 멀티캐스트 포트를 쓰므로, 멀티캐스트를 막는 네트워크에서는 기본 설정의 탐색이 이루어지지 않을 수 있다. 멀티캐스트가 되는지는 `ros2 multicast` 명령으로 시험한다.

### 3.4 ROS 2 데몬

마스터가 없으면 `ros2 node list` 같은 명령은 매번 탐색이 끝나기를 기다려야 해서 느려진다. 그래서 ROS 2는 ROS 그래프의 정보를 계속 모아 두는 백그라운드 프로세스인 **ROS 2 데몬(daemon)** 을 둔다 [15]. 데몬은 `ros2 node list`, `ros2 topic list` 같은 조회 명령을 처음 쓸 때 자동으로 시작된다. 데몬은 로컬호스트(127.0.0.1)로 통신하며 `ROS_DOMAIN_ID`를 포트 번호의 오프셋으로 쓰므로, 도메인 ID가 다르면 데몬도 따로 실행된다. 특정 데몬을 `ros2 daemon stop`으로 멈추려면 그 데몬과 같은 도메인 ID에서 명령을 실행해야 한다 [15].

> **주의:** 데몬은 마스터가 아니다. 데몬이 없어도 노드끼리는 탐색으로 연결되며, 데몬은 명령행 도구의 조회를 빠르게 할 뿐이다. 명령행 도구가 이미 종료된 노드를 계속 보여 주면 `ros2 daemon stop`으로 데몬을 멈춘 뒤 다시 조회한다.

---

<br>

## 4. QoS: 통신 품질의 설정

### 4.1 QoS 정책

ROS 1의 토픽은 주로 TCP 기반의 TCPROS로 메시지를 보내고, 개발자가 정할 수 있는 것은 큐 크기와 래치 여부 정도였다(6주차 3.3절, 3.6절). ROS 2는 DDS의 **QoS(Quality of Service, 서비스 품질)** 정책으로 전송 방식을 퍼블리셔와 서브스크라이버마다 고른다. 그래서 손실이 많은 무선 네트워크에서는 최선 노력 전송을, 놓치면 안 되는 명령에는 신뢰 전송을 쓰는 식으로 같은 시스템 안에서 토픽마다 다르게 설정할 수 있다 [16].

> **용어 정의:** **QoS 프로필(QoS profile)** 은 퍼블리셔, 서브스크라이버, 서비스 서버와 클라이언트 하나에 적용하는 QoS 정책 값들의 묶음이다 [16].

| 정책 | 값 | 뜻 | ROS 1에서 비슷한 것 |
|:-----|:-----|:-----|:-----|
| 이력(history) | keep last | 최근 N개의 메시지만 보관한다 | 큐 크기 |
| | keep all | 하부 미들웨어의 자원 한도 안에서 모두 보관한다 | |
| 깊이(depth) | 정수 N | keep last일 때 보관할 메시지 수 | 큐 크기의 값 |
| 신뢰성(reliability) | best effort | 메시지 전달을 시도하되 네트워크가 불안정하면 잃을 수 있다 | UDPROS |
| | reliable | 전달을 보장하며, 필요하면 여러 번 다시 보낸다 | TCPROS |
| 지속성(durability) | transient local | 퍼블리셔가 메시지를 보관할 책임을 지고, 늦게 연결된 서브스크라이버에도 보낸다 | 래치 |
| | volatile | 메시지를 보관하지 않는다 | 기본 동작 |
| 마감(deadline) | 시간 | 토픽에 메시지가 잇달아 발행되는 최대 간격 | 없음 |
| 수명(lifespan) | 시간 | 발행부터 수신까지 메시지를 오래되지 않은 것으로 보는 최대 시간. 넘은 메시지는 조용히 버려진다 | 없음 |
| 생존성(liveliness) | automatic | 노드의 퍼블리셔 하나가 발행하면 그 노드의 모든 퍼블리셔가 임대 기간만큼 살아 있다고 본다 | 없음 |
| | manual by topic | 퍼블리셔가 API로 직접 알려야 임대 기간만큼 살아 있다고 본다 | 없음 |
| 임대 기간(lease duration) | 시간 | 이 시간 안에 살아 있음을 알리지 않으면 퍼블리셔의 생존성을 잃었다고 본다 | 없음 |

*표 6. QoS 정책과 ROS 1의 비슷한 기능*

표 6의 오른쪽 열은 비슷한 역할을 짝지은 것이다. 이력과 깊이를 합친 것이 ROS 1의 큐 크기와 비슷하고, 신뢰 전송은 TCPROS, 최선 노력 전송은 UDPROS, transient local은 래치와 비슷하다 [16]. 다만 DDS의 신뢰 전송은 TCP가 아니라 UDP 위에서 재전송으로 이루어진다 [16].

> **용어 정의:** **최선 노력(best effort)** 은 메시지를 한 번 보내 보고 잃어도 다시 보내지 않는 신뢰성 정책이다. 센서 데이터처럼 최신 값이 중요하고 지난 값은 곧 쓸모없어지는 데이터에 알맞다 [16].

> **용어 정의:** **transient local** 은 퍼블리셔가 보낸 메시지를 보관할 책임을 지고, 나중에 연결된 서브스크라이버에도 보내 주는 지속성 정책이다 [16].

### 4.2 기본 프로필

ROS 2는 자주 쓰는 조합을 미리 정한 프로필로 제공한다 [16].

- **기본 프로필(퍼블리셔와 서브스크라이버):** keep last, 깊이 10, reliable, volatile이다. 6절의 코드처럼 `create_publisher`에 정수 10만 주면 이 프로필에 깊이 10을 쓴다는 뜻이 된다.
- **센서 데이터 프로필:** 최선 노력 전송과 더 작은 큐를 쓴다. 센서 데이터는 모든 메시지를 받는 것보다 제때 받는 것이 중요하기 때문이다. rclcpp에서는 `rclcpp::SensorDataQoS()`로 쓴다 [17].

### 4.3 요청과 제공의 호환 규칙

ROS 1에서는 토픽 이름과 메시지 형식이 같으면 퍼블리셔와 서브스크라이버가 항상 연결되었다. ROS 2에서는 QoS도 맞아야 한다 [16]. 판정은 **요청과 제공(request vs offered)** 모델을 따른다. 퍼블리셔는 자신이 줄 수 있는 품질을 제공하고, 서브스크라이버는 최소한 받아야 할 품질을 요청한다. 제공이 요청보다 같거나 엄격할 때만 연결이 맺어진다 [16].

| 퍼블리셔 (제공) | 서브스크라이버 (요청) | 연결 |
|:-----|:-----|:-----|
| best effort | best effort | 된다 |
| best effort | reliable | 되지 않는다 |
| reliable | best effort | 된다 |
| reliable | reliable | 된다 |

*표 7. 신뢰성 정책의 호환*

| 퍼블리셔 (제공) | 서브스크라이버 (요청) | 연결 | 받는 메시지 |
|:-----|:-----|:-----|:-----|
| volatile | volatile | 된다 | 새 메시지 |
| volatile | transient local | 되지 않는다 | 없음 |
| transient local | volatile | 된다 | 새 메시지 |
| transient local | transient local | 된다 | 새 메시지와 보관된 이전 메시지 |

*표 8. 지속성 정책의 호환*

여러 정책 가운데 하나라도 호환되지 않으면 연결되지 않는다. 신뢰성이 호환되어도 지속성이 호환되지 않으면 연결은 맺어지지 않는다 [16]. 표 7과 8은 같은 규칙에서 나온다. "더 엄격한" 쪽은 reliable과 transient local이므로, 서브스크라이버가 이것을 요청하는데 퍼블리셔가 더 느슨한 쪽(best effort나 volatile)을 제공하면 요청을 채울 수 없다.

호환되지 않는 짝이 생기면 퍼블리셔에는 "offered incompatible QoS" 이벤트가, 서브스크라이버에는 "requested incompatible QoS" 이벤트가 생긴다. 노드는 이 이벤트에 콜백을 등록해 처리할 수 있다 [16].

### 4.4 예제: 연결되지 않는 토픽 찾기

**예제 1. LiDAR 토픽.** LiDAR 드라이버가 포인트 클라우드 토픽 `/points`를 센서 데이터 프로필(best effort)로 발행한다. 6절의 controller처럼 정수 10만 주어 기본 프로필(reliable)로 이 토픽을 구독하는 노드를 만들었다.

1. 토픽 이름과 형식은 같으므로 ROS 1이었다면 연결된다.
2. 신뢰성은 퍼블리셔가 best effort를 제공하고 서브스크라이버가 reliable을 요청하므로, 표 7의 둘째 행에 해당해 연결되지 않는다.
3. 그래서 `ros2 topic list`에는 `/points`가 보이지만 서브스크라이버의 콜백은 한 번도 불리지 않는다.
4. `ros2 topic info /points --verbose`는 토픽의 퍼블리셔와 서브스크라이버를 QoS와 함께 보여 주므로 [18], 두 쪽의 신뢰성이 다른 것을 확인할 수 있다.
5. 서브스크라이버의 QoS를 `rclcpp::SensorDataQoS()`로 바꾸면 양쪽 모두 best effort가 되어 연결된다. 거꾸로 퍼블리셔를 reliable로 바꾸어도 표 7의 넷째 행이 되어 연결되지만, 무선 구간에서 재전송 때문에 지연이 커질 수 있다.

**예제 2. 한 번만 발행하는 지도.** 지도 서버가 시작할 때 지도를 한 번만 발행하고, 시각화 도구가 몇 초 뒤에 실행되어 구독한다. 6주차 3.6절의 래치처럼, 늦게 연결된 서브스크라이버도 지도를 받아야 한다.

1. 퍼블리셔와 서브스크라이버가 모두 volatile이면 연결은 되지만, 지도는 서브스크라이버가 연결되기 전에 이미 발행되었으므로 받지 못한다(표 8의 첫째 행).
2. 퍼블리셔만 transient local로 바꾸면 연결은 되지만 서브스크라이버가 volatile을 요청했으므로 새 메시지만 받는다. 지도는 다시 발행되지 않으므로 역시 받지 못한다(셋째 행).
3. 퍼블리셔와 서브스크라이버를 모두 transient local로 하면 보관된 지도가 늦게 연결된 서브스크라이버에도 전달된다(넷째 행).
4. 서브스크라이버만 transient local로 하면 연결 자체가 맺어지지 않는다(둘째 행).

> **주의:** QoS가 맞지 않아 연결되지 않은 토픽은 오류 메시지 없이 조용히 메시지가 오지 않는 것처럼 보일 수 있다. 토픽 목록에 토픽이 있는데 메시지가 오지 않으면 먼저 `ros2 topic info --verbose`로 양쪽의 QoS를 비교한다.

---

<br>

## 5. 작업 공간과 빌드

### 5.1 colcon과 ament

5주차 3절의 catkin 작업 공간은 `catkin_make`로 빌드했다. ROS 2는 빌드 도구 **colcon** 을 쓴다. colcon은 catkin_make, catkin_make_isolated, catkin_tools, ament_tools를 이어 발전시킨 도구로 [19], 4주차 6절에서 Autoware.ai를 빌드할 때와 14주차 2절에서 Autoware 노드를 빌드할 때 이미 `colcon build`를 썼다. 그때는 colcon이 catkin 패키지를 빌드했고, ROS 2에서는 ament 패키지를 빌드한다.

> **용어 정의:** **ament** 는 ROS 2 패키지의 빌드 체계이다. C++ 패키지는 CMake에 ament의 편의 함수를 더한 **ament_cmake** 빌드 형식을, Python 패키지는 setuptools 기반의 **ament_python** 빌드 형식을 쓴다 [19], [20].

ROS 2 작업 공간은 다음 폴더로 이루어진다 [19].

| 폴더 | 내용 | catkin의 대응 (5주차 표 2) |
|:-----|:-----|:-----|
| `src` | 패키지의 소스 코드 | 소스 공간 `src` |
| `build` | 패키지마다 만들어지는 중간 파일 | 빌드 공간 `build` |
| `install` | 패키지마다 설치된 결과와 환경 설정 스크립트 | 설치 공간 `install` |
| `log` | colcon을 실행할 때마다 남는 기록 | 없음 |

*표 9. colcon 작업 공간의 폴더*

catkin의 개발 공간 `devel`은 없다. 빌드한 결과는 언제나 `install`에 설치되고, 노드는 거기서 실행된다. 파이썬 스크립트나 launch 파일을 고칠 때마다 다시 설치하지 않으려면 `colcon build --symlink-install`로 설치 공간에 복사본 대신 소스에 대한 심볼릭 링크를 만든다 [19]. 메모리가 적은 컴퓨터에서 빌드가 멈추면 `--executor sequential`로 패키지를 하나씩 빌드한다 [19].

작업 공간을 만들고 빌드하는 순서는 다음과 같다 [21].

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
# create (or clone) packages here, then:
cd ~/ros2_ws
rosdep install -i --from-path src --rosdistro jazzy -y
colcon build
```

`rosdep install`은 `src`에 있는 패키지의 `package.xml`이 요구하는 의존 패키지를 찾아 설치한다(4주차 3절의 rosdep). ROS 1처럼 `catkin_init_workspace`로 작업 공간을 초기화하는 단계는 없다. `src` 폴더만 있으면 그 위의 폴더가 작업 공간이 된다.

### 5.2 언더레이와 오버레이

5주차 3.2절에서 `devel/setup.bash`가 기존 ROS 설치 위에 작업 공간을 덧씌우는 구조를 **오버레이(overlay)** 라 했다. ROS 2도 같은 구조를 쓰며, 아래에 깔리는 환경을 **언더레이(underlay)** 라 부른다 [21].

> **용어 정의:** **언더레이(underlay)** 는 작업 공간을 빌드하기 전에 불러온 기존 환경으로, 보통 `/opt/ros/jazzy`의 ROS 2 설치이다. 언더레이에는 오버레이 패키지가 의존하는 패키지가 모두 있어야 한다 [21].

```mermaid
flowchart TB
    O["오버레이: ~/ros2_ws/install<br>hello_ros 등 직접 만든 패키지"]
    U["언더레이: /opt/ros/jazzy<br>rclcpp, std_msgs, turtlesim 등"]
    O -- "의존한다" --> U
```

*그림 3. 언더레이 위에 놓이는 오버레이 작업 공간*

- 오버레이에 언더레이와 같은 이름의 패키지가 있으면 오버레이의 것이 우선한다 [21].
- 빌드는 언더레이를 불러온 터미널에서 하고, 오버레이는 빌드한 터미널이 아니라 **새 터미널**에서 불러온다. 빌드한 터미널에서 오버레이를 불러오면 환경이 꼬일 수 있기 때문이다 [21].
- `install/local_setup.bash`는 그 작업 공간의 패키지만 환경에 더하고, `install/setup.bash`는 작업 공간을 만들 때 쓴 언더레이까지 함께 더한다. 그래서 언더레이의 `setup.bash`를 불러온 뒤 오버레이의 `local_setup.bash`를 불러오는 것은 오버레이의 `setup.bash` 하나를 불러오는 것과 같다 [21].

```bash
# in a new terminal
source /opt/ros/jazzy/setup.bash      # underlay
cd ~/ros2_ws
source install/local_setup.bash       # overlay only
```

### 5.3 package.xml과 CMakeLists.txt

5주차 3.3\~3.5절의 `hello_ros` 패키지를 ROS 2 패키지로 만든다. 패키지는 `catkin_create_pkg` 대신 `ros2 pkg create`로 만든다 [20].

```bash
cd ~/ros2_ws/src
ros2 pkg create --build-type ament_cmake --license Apache-2.0 \
  hello_ros
```

`package.xml`은 REP 149의 형식 3을 쓴다(5주차의 catkin 패키지는 형식 2). 형식 2도 ROS 2에서 지원된다 [19]. 바뀌는 부분은 빌드 도구 의존성과 `export` 절이다 [22].

```xml
<?xml version="1.0"?>
<package format="3">
  <name>hello_ros</name>
  <version>0.0.0</version>
  <description>hello_dsc and controller in ROS 2</description>
  <maintainer email="user@example.com">user</maintainer>
  <license>Apache-2.0</license>

  <buildtool_depend>ament_cmake</buildtool_depend>

  <depend>rclcpp</depend>
  <depend>std_msgs</depend>

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
```

- **`<buildtool_depend>ament_cmake</buildtool_depend>`:** 5주차의 `catkin` 대신 ament_cmake를 빌드 도구로 쓴다.
- **`<depend>`:** 빌드할 때와 실행할 때 모두 필요한 의존성이다. roscpp 대신 rclcpp에 의존한다.
- **`<export><build_type>`:** colcon이 이 패키지를 어떤 형식으로 빌드할지 정한다. catkin 패키지에는 없던 항목이다.

`CMakeLists.txt`는 다음과 같다. ROS 2 문서의 Rolling 튜토리얼 [23]과 C++ 패키지 이전 안내 [22]를 따랐다.

```cmake
cmake_minimum_required(VERSION 3.14.4)
project(hello_ros)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(hello_dsc src/hello_dsc.cpp)
target_link_libraries(hello_dsc PUBLIC
  rclcpp::rclcpp ${std_msgs_TARGETS})

add_executable(controller src/controller.cpp)
target_link_libraries(controller PUBLIC
  rclcpp::rclcpp ${std_msgs_TARGETS})

install(TARGETS hello_dsc controller
  DESTINATION lib/${PROJECT_NAME})

ament_package()
```

- **`cmake_minimum_required(VERSION 3.14.4)`:** ROS 2는 ROS 1보다 새 CMake를 쓰며, 최소 버전은 REP 2000이 배포판마다 정한 값을 쓴다. 3.14.4는 Humble의 값이다 [22].
- **`find_package` 여러 줄:** 5주차의 `find_package(catkin REQUIRED COMPONENTS roscpp std_msgs)` 한 줄 대신 패키지마다 `find_package`를 부른다 [22].
- **`target_link_libraries(... rclcpp::rclcpp ${std_msgs_TARGETS})`:** `${catkin_LIBRARIES}` 같은 변수 대신 CMake 타깃에 링크한다. 메시지 패키지는 `${패키지_TARGETS}` 변수를 쓴다 [22]. Jazzy의 튜토리얼은 `ament_target_dependencies(hello_dsc rclcpp std_msgs)`처럼 쓰지만 [24], 이 매크로는 Kilted에서 사용 중단(deprecated)되어 빌드할 때 경고를 낸다 [25].
- **`install(TARGETS ... DESTINATION lib/${PROJECT_NAME})`:** 실행 파일을 설치 공간에 넣는다. 이 줄이 없으면 `ros2 run`이 실행 파일을 찾지 못한다 [23].
- **`ament_package()`:** 5주차의 `catkin_package()` 대신 파일 끝에서 부른다 [22].

### 5.4 catkin 명령과의 대응

| 일 | ROS 1 (catkin, 5주차 3절) | ROS 2 (colcon, ament) |
|:-----|:-----|:-----|
| 작업 공간 초기화 | `catkin_init_workspace` | 필요 없다 (`src`만 만든다) |
| 패키지 만들기 | `catkin_create_pkg hello_ros std_msgs roscpp` | `ros2 pkg create --build-type ament_cmake hello_ros` |
| 전체 빌드 | `catkin_make` | `colcon build` |
| 패키지 하나만 빌드 | `catkin_make --pkg hello_ros` | `colcon build --packages-select hello_ros` |
| 환경 불러오기 | `source devel/setup.bash` | `source install/setup.bash` |
| 빌드 도구 의존성 | `<buildtool_depend>catkin</buildtool_depend>` | `<buildtool_depend>ament_cmake</buildtool_depend>` |
| 의존 패키지 찾기 | `find_package(catkin REQUIRED COMPONENTS ...)` | 패키지마다 `find_package(... REQUIRED)` |
| 링크 | `${catkin_LIBRARIES}` | `rclcpp::rclcpp`, `${std_msgs_TARGETS}` |
| 패키지 선언 | `catkin_package()` | `ament_package()` |
| 빌드에서 뺄 패키지 | `CATKIN_IGNORE` 파일 | `COLCON_IGNORE` 파일 |

*표 10. catkin과 colcon, ament의 대응*

---

<br>

## 6. rclcpp로 다시 쓴 노드

### 6.1 퍼블리셔 hello_dsc

5주차 6.4절의 `hello_dsc`는 `ros::Rate`로 10 Hz를 맞추며 `hello_dsc_test` 토픽에 `hello world N`을 발행했다. 같은 노드를 rclcpp로 쓰면 다음과 같다. ROS 2 공식 튜토리얼의 퍼블리셔 [24]와 같은 구조로 썼다.

```cpp
// Node 1 (ROS 2)

#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class HelloDsc : public rclcpp::Node
{
public:
  HelloDsc()
  : Node("hello_dsc"), count_(0)
  {
    pub_ = this->create_publisher<std_msgs::msg::String>(
      "hello_dsc_test", 10);
    timer_ = this->create_wall_timer(
      100ms, [this]() { this->on_timer(); });
  }

private:
  void on_timer()
  {
    auto msg = std_msgs::msg::String();
    msg.data = "hello world " + std::to_string(count_++);
    RCLCPP_INFO(this->get_logger(), "%s", msg.data.c_str());
    pub_->publish(msg);
  }

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  int count_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HelloDsc>());
  rclcpp::shutdown();
  return 0;
}
```

가장 큰 차이는 구조이다. 5주차의 코드는 `main` 안의 `while (ros::ok())` 반복문이 발행하고 쉬기를 되풀이했다. 이 코드에는 반복문이 없다. 생성자에서 퍼블리셔와 0.1초짜리 타이머를 만들어 두면, `rclcpp::spin`이 0.1초마다 타이머 콜백 `on_timer`를 불러 발행한다.

### 6.2 hello_dsc의 줄 단위 분석

- **`#include "rclcpp/rclcpp.hpp"`:** 5주차 5.1절의 `ros/ros.h`에 해당하는 rclcpp의 헤더이다.
- **`#include "std_msgs/msg/string.hpp"`:** 메시지 헤더는 패키지 이름 뒤에 `msg` 폴더가 들어가고, 파일 이름이 `String.h`에서 밑줄로 나눈 소문자 `string.hpp`로 바뀐다. C++ 형식 이름도 `std_msgs::String`에서 `std_msgs::msg::String`으로 바뀐다 [22].
- **`using namespace std::chrono_literals;`:** `100ms`처럼 시간 단위를 붙인 숫자를 쓰게 해 준다.
- **`class HelloDsc : public rclcpp::Node`:** ROS 2의 노드는 `rclcpp::Node`를 상속한 클래스로 쓰는 것이 관례이다. 5주차의 `ros::NodeHandle`이 하던 일(퍼블리셔와 서브스크라이버 만들기)을 노드 객체가 직접 한다.
- **`: Node("hello_dsc"), count_(0)`:** 부모 클래스의 생성자에 노드 이름을 넘긴다. 5주차 5.3절에서 `ros::init`의 세 번째 인자로 주던 노드 이름이 여기로 옮겨 왔다.
- **`create_publisher<std_msgs::msg::String>("hello_dsc_test", 10)`:** 5주차의 `advertise`에 해당한다. 두 번째 인자는 ROS 1의 큐 크기 대신 QoS이다. 정수만 주면 4.2절의 기본 프로필에 깊이를 그 값으로 쓴다. 5주차처럼 1000을 주어도 된다.
- **`create_wall_timer(100ms, ...)`:** 0.1초마다 콜백을 부르는 타이머를 만든다. 5주차 6.4절의 `ros::Rate loop_rate(10)`과 `loop_rate.sleep()`이 하던 주기 맞추기를 대신한다. 7주차 5.2절의 `ros::Timer`와 같은 생각이다.
- **`[this]() { this->on_timer(); }`:** 타이머가 부를 람다 함수이다. `this`를 캡처해 멤버 함수 `on_timer`를 부른다.
- **`msg.data = "hello world " + std::to_string(count_++);`:** 5주차의 `std::stringstream` 대신 `std::to_string`으로 문자열을 만든다. 어느 쪽을 써도 된다.
- **`RCLCPP_INFO(this->get_logger(), "%s", ...)`:** 5주차 5.7절의 `ROS_INFO`에 해당한다. 첫 인자로 로거 객체를 받는다는 점이 다르며, 출력에 노드 이름이 붙는다 [24], [26].
- **`pub_->publish(msg);`:** 퍼블리셔가 스마트 포인터이므로 `.` 대신 `->`로 부른다.
- **`rclcpp::init(argc, argv);`:** rclcpp를 초기화한다. 명령행 인자는 8.1절의 `--ros-args` 처리에 쓰인다.
- **`rclcpp::spin(std::make_shared<HelloDsc>());`:** 노드를 만들고, 종료될 때까지 타이머와 구독의 콜백을 처리한다. 6주차 3.5절의 `ros::spin`과 같은 역할이며, 7.1절에서 보듯 안에서는 단일 스레드 실행기가 돈다.
- **`rclcpp::shutdown();`:** `Ctrl + C`로 `spin`이 반환하면 rclcpp를 정리한다.

### 6.3 서브스크라이버 controller

6주차 3.2절의 `controller`는 `hello_dsc_test`를 구독하고 받은 문자열을 `hello_dsc_check: [...]` 형식으로 출력했다. rclcpp로 쓰면 다음과 같다. 공식 튜토리얼의 서브스크라이버 [24]와 같은 구조이다.

```cpp
// Node 2 (ROS 2)

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

class Controller : public rclcpp::Node
{
public:
  Controller()
  : Node("controller")
  {
    sub_ = this->create_subscription<std_msgs::msg::String>(
      "hello_dsc_test", 10,
      [this](std_msgs::msg::String::UniquePtr msg) {
        RCLCPP_INFO(this->get_logger(),
          "hello_dsc_check: [%s]", msg->data.c_str());
      });
  }

private:
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Controller>());
  rclcpp::shutdown();
  return 0;
}
```

- **`create_subscription<std_msgs::msg::String>(...)`:** 6주차의 `n.subscribe`에 해당한다. ROS 1에서는 콜백의 매개변수 형식으로 메시지 형식이 정해져 템플릿 인자를 적지 않았지만, rclcpp에서는 템플릿 인자로 메시지 형식을 적는다.
- **`10`:** 6주차의 큐 크기 1000 자리에 오는 QoS이다. 퍼블리셔와 마찬가지로 기본 프로필에 깊이 10이다. 퍼블리셔도 기본 프로필이므로 4.3절의 규칙으로 두 노드는 연결된다.
- **`[this](std_msgs::msg::String::UniquePtr msg) {...}`:** 메시지가 도착할 때마다 불리는 콜백이다. 6주차의 `SensorCallback`처럼 따로 함수를 만들어도 되지만, 튜토리얼처럼 람다로 쓰면 노드의 로거를 바로 쓸 수 있다. 메시지는 포인터로 넘어오므로 6주차와 같이 `msg->data`로 접근한다.
- **`sub_` 멤버:** 6주차에서 `ros::Subscriber` 객체가 사라지면 구독이 취소되었듯이, rclcpp에서도 `create_subscription`이 돌려준 포인터를 멤버로 보관해야 구독이 유지된다.

### 6.4 roscpp와 rclcpp의 대응

| 일 | roscpp (5\~7주차) | rclcpp |
|:-----|:-----|:-----|
| 헤더 | `ros/ros.h` | `rclcpp/rclcpp.hpp` |
| 메시지 헤더와 형식 | `std_msgs/String.h`, `std_msgs::String` | `std_msgs/msg/string.hpp`, `std_msgs::msg::String` |
| 초기화 | `ros::init(argc, argv, "name")` | `rclcpp::init(argc, argv)`, 노드 이름은 `Node("name")` |
| 노드 | `ros::NodeHandle n` | `rclcpp::Node`를 상속한 클래스 |
| 퍼블리셔 | `n.advertise<T>("topic", 1000)` | `create_publisher<T>("topic", 10)` |
| 서브스크라이버 | `n.subscribe("topic", 1000, cb)` | `create_subscription<T>("topic", 10, cb)` |
| 반복 조건 | `while (ros::ok())` | 타이머와 `rclcpp::spin` (반복문을 쓰면 `rclcpp::ok()`) |
| 주기 | `ros::Rate`, `ros::Timer` | `create_wall_timer` (`rclcpp::Rate`도 있다) |
| 로그 | `ROS_INFO(...)` | `RCLCPP_INFO(get_logger(), ...)` |
| 콜백 처리 | `ros::spin()`, `ros::spinOnce()` | `rclcpp::spin(node)`, 실행기 |
| 종료 | `return 0` | `rclcpp::shutdown()` 뒤 `return 0` |

*표 11. roscpp와 rclcpp API의 대응*

표 11의 반복 조건과 주기 행처럼 5주차 코드의 반복문 구조를 그대로 옮길 수도 있다. ROS 2 문서의 이전 예제는 `rclcpp::Node::make_shared("talker")`로 노드를 만들고, `rclcpp::Rate loop_rate(10)`과 `while (rclcpp::ok())` 반복문 안에서 `rclcpp::spin_all(node, 0s)`로 그때까지 도착한 콜백을 처리한다 [26]. `rclcpp::Rate`는 `ros::Rate`를 거의 그대로 대신한다 [22]. 다만 새로 쓰는 노드는 6.1절처럼 클래스와 타이머로 쓰는 것이 공식 튜토리얼의 방식이고, 7절의 실행기와 콜백 그룹도 이 구조를 전제로 한다.

### 6.5 빌드와 실행

```bash
cd ~/ros2_ws
colcon build --packages-select hello_ros
```

```bash
# terminal 1
source ~/ros2_ws/install/setup.bash
ros2 run hello_ros hello_dsc
```

```bash
# terminal 2
source ~/ros2_ws/install/setup.bash
ros2 run hello_ros controller
```

`roscore`를 먼저 실행하지 않는다는 점이 6주차 3.6절과 다르다. 두 노드는 3.2절의 탐색으로 서로를 찾는다. `ros2 run <패키지> <실행 파일>`은 `rosrun`에 해당한다 [27]. 6주차 5.4절의 명령행 도구도 같은 방식으로 바뀐다.

```bash
ros2 node list
ros2 topic list -t
ros2 topic echo /hello_dsc_test
ros2 topic hz /hello_dsc_test
```

`ros2 topic list -t`는 토픽 이름과 함께 메시지 형식을 보여 주고, `ros2 topic hz`는 발행 빈도를 잰다 [18]. 타이머의 주기가 0.1초이므로 약 10 Hz가 나와야 한다.

---

<br>

## 7. 실행기와 콜백 그룹

### 7.1 실행기

6주차 3.4절에서 roscpp는 도착한 메시지의 콜백을 콜백 큐에 넣고, `ros::spin`이 큐에서 꺼내 실행했다. rclcpp에서 이 일을 맡는 것이 실행기이다.

> **용어 정의:** **실행기(executor)** 는 운영체제의 스레드 하나 이상으로 구독, 타이머, 서비스 서버 등의 콜백을 들어온 메시지와 이벤트에 따라 실행하는 rclcpp의 객체이다 [17].

6.1절의 `rclcpp::spin(node)`는 다음 코드를 줄여 쓴 것이다 [17].

```cpp
rclcpp::executors::SingleThreadedExecutor executor;
executor.add_node(node);
executor.spin();
```

ROS 1과의 중요한 차이는 메시지가 머무는 곳이다. 들어온 메시지는 클라이언트 라이브러리의 큐에 쌓이지 않고, 콜백이 처리하려고 꺼낼 때까지 미들웨어(DDS)에 보관된다 [17]. 그래서 ROS 1의 서브스크라이버 큐 크기에 해당하는 값은 4절의 QoS 깊이이다.

rclcpp는 세 가지 실행기를 제공한다 [17].

- **단일 스레드 실행기(`SingleThreadedExecutor`):** `spin`을 부른 스레드 하나가 모든 콜백을 차례로 실행한다. `rclcpp::spin`이 쓰는 실행기이다.
- **멀티스레드 실행기(`MultiThreadedExecutor`):** 정한 수의 스레드를 만들어 여러 메시지와 이벤트를 병렬로 처리한다.
- **정적 단일 스레드 실행기(`StaticSingleThreadedExecutor`):** 노드의 구독, 타이머 등을 매번 다시 살피는 비용을 줄인 단일 스레드 실행기이다. 모든 구독과 타이머를 초기화 때 만드는 노드에만 쓴다.

세 실행기 모두 `add_node`로 노드 여러 개를 함께 처리할 수 있다 [17]. 콜백의 처리 시간이 메시지가 들어오는 간격보다 짧으면 대체로 들어온 순서대로 처리되지만, 처리가 밀리면 순서가 들어온 순서와 달라질 수 있다. 실행 시간과 순서를 엄격히 정해야 하는 실시간 응용에는 이 실행기들이 알맞지 않다 [17].

### 7.2 콜백 그룹

멀티스레드 실행기에서 어떤 콜백끼리 동시에 실행되어도 되는지를 정하는 것이 콜백 그룹이다.

> **용어 정의:** **콜백 그룹(callback group)** 은 콜백들을 묶어 동시 실행 여부를 정하는 단위이다. **상호 배제(mutually exclusive)** 그룹의 콜백은 서로 병렬로 실행되지 않고, **재진입(reentrant)** 그룹의 콜백은 병렬로 실행될 수 있다. 서로 다른 그룹의 콜백은 병렬로 실행될 수 있다 [17], [28].

콜백 그룹을 정하지 않고 만든 구독과 타이머는 모두 노드의 **기본 콜백 그룹**에 들어가며, 기본 콜백 그룹은 상호 배제 그룹이다 [28]. 그래서 6.1절과 6.3절의 노드처럼 그룹을 정하지 않으면, 멀티스레드 실행기를 써도 한 노드의 콜백은 하나씩만 실행된다. 콜백 그룹은 `create_callback_group`으로 만들고, 구독은 `rclcpp::SubscriptionOptions`의 `callback_group`으로, 타이머는 `create_wall_timer`의 세 번째 인자로 그룹을 지정한다 [17], [28].

콜백 그룹을 고르는 기준은 다음과 같다 [28].

- 자기 자신과 병렬로 실행되면 안 되는 콜백은 상호 배제 그룹에 넣는다.
- 서로 병렬로 실행되면 안 되는 콜백들은 같은 상호 배제 그룹에 넣는다.
- 병렬로 실행되어도 되는 콜백들은 서로 다른 상호 배제 그룹에 넣거나, 자기 자신과도 병렬로 실행되어도 되면 재진입 그룹에 넣는다.

> **[운영체제]** 두 스레드가 같은 변수를 동시에 읽고 쓰면 실행 순서에 따라 결과가 달라지는 데이터 경쟁이 생긴다. 뮤텍스(mutex)는 한 번에 한 스레드만 임계 구역에 들어가게 하는 잠금이며, C++에서는 `std::mutex`와 `std::lock_guard`로 쓴다(7주차 3.6절).

### 7.3 예제: 주기가 다른 두 타이머

7주차 4절의 `thread_prac`은 pthread 두 개로 `Lidar_test`(문자열)와 `safety_test`(정수)를 1 Hz로, `compute_test_1`(정수 100)을 10 Hz로 발행했고, 7주차 5절은 같은 일을 `ros::Rate`, `ros::Timer`, 멀티스레드 스피너로 하는 방법을 비교했다. rclcpp에서는 타이머 두 개를 서로 다른 콜백 그룹에 넣고 멀티스레드 실행기로 돌린다.

```cpp
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int16.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class HelloDsc : public rclcpp::Node
{
public:
  HelloDsc()
  : Node("hello_dsc")
  {
    lidar_pub_ = create_publisher<std_msgs::msg::String>(
      "Lidar_test", 10);
    safety_pub_ = create_publisher<std_msgs::msg::Int16>(
      "safety_test", 10);
    compute_pub_ = create_publisher<std_msgs::msg::Int16>(
      "compute_test_1", 10);

    group_1_ = create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);
    group_2_ = create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);

    timer_1_ = create_wall_timer(
      1s, [this]() { publishLidarAndSafety(); }, group_1_);
    timer_2_ = create_wall_timer(
      100ms, [this]() { publishCompute(); }, group_2_);
  }

private:
  void publishLidarAndSafety()  // timer 1: every 1 s
  {
    std_msgs::msg::String msg;
    msg.data = "Lidar data " + std::to_string(count_);
    std_msgs::msg::Int16 msg_safety;
    msg_safety.data = true_false_test_;
    lidar_pub_->publish(msg);
    safety_pub_->publish(msg_safety);

    count_++;
    true_false_test_ = (true_false_test_ == 0) ? 1 : 0;

    std::lock_guard<std::mutex> lock(mutex_);
    thread_num_test_++;         // shared with timer 2
  }

  void publishCompute()         // timer 2: every 0.1 s
  {
    int value;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      value = thread_num_test_;
    }
    RCLCPP_INFO(get_logger(), "thread_num_test: [%d]", value);

    std_msgs::msg::Int16 msg_compute;
    msg_compute.data = 100;
    compute_pub_->publish(msg_compute);
  }

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr lidar_pub_;
  rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr safety_pub_;
  rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr compute_pub_;
  rclcpp::CallbackGroup::SharedPtr group_1_;
  rclcpp::CallbackGroup::SharedPtr group_2_;
  rclcpp::TimerBase::SharedPtr timer_1_;
  rclcpp::TimerBase::SharedPtr timer_2_;
  std::mutex mutex_;
  int count_ = 0;
  int16_t true_false_test_ = 0;
  int thread_num_test_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<HelloDsc>();
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
```

```mermaid
flowchart LR
    subgraph EX["MultiThreadedExecutor"]
        TH1["스레드 1"]
        TH2["스레드 2"]
    end
    subgraph G1["group_1 (상호 배제)"]
        T1["timer_1: 1초<br>Lidar_test, safety_test"]
    end
    subgraph G2["group_2 (상호 배제)"]
        T2["timer_2: 0.1초<br>compute_test_1"]
    end
    EX --> G1
    EX --> G2
    T1 -- "thread_num_test (뮤텍스)" --- T2
```

*그림 4. 서로 다른 콜백 그룹에 넣은 두 타이머와 멀티스레드 실행기*

코드를 7주차의 `thread_prac`과 맞대어 읽는다.

1. **스레드 대신 타이머:** 7주차의 `thread_1`과 `thread_2` 함수 몸체가 `publishLidarAndSafety`와 `publishCompute`가 되었다. 함수 이름은 7주차 5.1절에서 반복문 몸체를 함수로 묶은 이름을 따랐다. `usleep(1000000)`과 `usleep(100000)` 대신 타이머의 주기 `1s`와 `100ms`가 주기를 정한다. 스레드를 직접 만들고 분리하는 코드(7주차 2절)도 사라진다.
2. **두 그룹:** 두 타이머를 서로 다른 상호 배제 그룹에 넣었으므로, 멀티스레드 실행기는 두 콜백을 서로 다른 스레드에서 동시에 실행할 수 있다. 1 Hz 콜백이 오래 걸려도 10 Hz 콜백이 제때 실행된다. 7주차 5.3절의 `ros::Timer`와 멀티스레드 스피너를 함께 쓴 구성에 해당한다.
3. **공유 데이터:** `count_`와 `true_false_test_`는 타이머 1만 쓰므로 보호할 필요가 없다. `thread_num_test_`는 타이머 1이 늘리고 타이머 2가 읽으며 두 콜백은 동시에 실행될 수 있으므로, 7주차 3.6절처럼 뮤텍스로 보호한다. `std::lock_guard`는 만들어질 때 잠그고 블록을 벗어날 때 자동으로 푼다.
4. **한 그룹에 넣으면:** 두 타이머를 그룹 없이 만들면 둘 다 기본 콜백 그룹(상호 배제)에 들어간다. 그러면 멀티스레드 실행기를 써도 두 콜백은 동시에 실행되지 않으므로 뮤텍스가 필요 없지만, 한 콜백이 오래 걸리면 다른 콜백이 기다린다. 7주차 5.2절의 `ros::Timer`와 `ros::spin` 구성과 같다.
5. **그룹 객체 보관:** `group_1_`과 `group_2_`를 멤버로 보관한다. 콜백 그룹은 노드가 실행되는 동안 클래스 멤버 등으로 보관해야 하며, 그렇지 않으면 실행기가 그 콜백을 부르지 못한다 [17].

| 7주차의 방법 (7주차 표 5) | rclcpp의 대응 | 공유 데이터 보호 |
|:-----|:-----|:-----|
| pthread와 `usleep` | 타이머 두 개, 서로 다른 그룹, 멀티스레드 실행기 | 필요하다 |
| 단일 스레드와 `ros::Rate` | `rclcpp::Rate`와 `while (rclcpp::ok())` | 필요 없다 |
| `ros::Timer`와 `ros::spin` | 타이머 두 개, 기본 그룹, `rclcpp::spin` | 필요 없다 |
| `ros::Timer`와 멀티스레드 스피너 | 타이머 두 개, 서로 다른 그룹, 멀티스레드 실행기 | 필요하다 |

*표 12. 주기가 다른 일을 하는 7주차의 방법과 rclcpp의 대응*

> **주의:** 멀티스레드 실행기만 쓰고 콜백 그룹을 나누지 않으면 병렬 실행이 일어나지 않는다. 거꾸로 그룹을 나누어 병렬 실행을 허용했으면, 두 콜백이 함께 쓰는 데이터가 있는지 반드시 살펴 보호해야 한다.

---

<br>

## 8. 매개변수와 launch

### 8.1 노드마다 선언하는 매개변수

1주차 2.2절과 2.3절의 ROS 1 매개변수는 마스터 안의 매개변수 서버에 있는 공유 사전이었다. ROS 2에는 마스터가 없으므로 매개변수 서버도 없다. 매개변수는 **노드마다** 있으며, 노드가 살아 있는 동안만 존재한다 [29].

- **선언:** 노드는 받을 매개변수를 기본적으로 미리 선언해야 한다. 선언할 때 이름과 기본값(그로써 형식)을 정한다 [29].
- **형식:** bool, int64, float64, string, byte 배열, bool 배열, int64 배열, float64 배열, string 배열이다. 실행 중에 매개변수의 형식을 바꾸려 하면 기본적으로 실패한다 [29].
- **변경 알림:** 매개변수가 바뀌기 전과 뒤에 불리는 콜백을 등록해, 잘못된 값을 거부하거나 바뀐 값에 반응할 수 있다 [29].
- **외부에서 다루기:** 노드는 `/<노드 이름>/describe_parameters` 같은 매개변수 서비스를 자동으로 가지며, `ros2 param` 명령은 이 서비스를 이용한다 [29].

6.1절의 `hello_dsc`에 메시지 앞머리를 정하는 매개변수를 더하면 다음과 같다. 공식 튜토리얼 [30]과 같은 방식이다.

```cpp
// in the constructor of HelloDsc (Section 6.1)
this->declare_parameter("prefix", "hello world");

// in on_timer()
std::string prefix =
  this->get_parameter("prefix").as_string();
msg.data = prefix + " " + std::to_string(count_++);
```

실행할 때 `--ros-args` 뒤에 `-p`로 처음 값을 준다. 실행 중에는 `ros2 param` 명령으로 목록을 보고 값을 바꾼다 [30], [31].

```bash
ros2 run hello_ros hello_dsc --ros-args -p prefix:=hi
ros2 param list
ros2 param set /hello_dsc prefix bye
ros2 param describe /hello_dsc prefix
```

`--ros-args`는 노드 이름과 이름 공간의 재지정에도 쓴다. 5주차 5.2절에서 `__name:=hello2`로 바꾸던 노드 이름은 ROS 2에서 `-r __node:=hello2`로 바꾼다 [31].

| 일 | ROS 1 | ROS 2 |
|:-----|:-----|:-----|
| 토픽 이름 재지정 | `foo:=bar` | `--ros-args -r foo:=bar` |
| 매개변수 | `_foo:=bar` | `--ros-args -p foo:=bar` |
| 노드 이름 | `__name:=foo` | `--ros-args -r __node:=foo` |
| 이름 공간 | `__ns:=foo` | `--ros-args -r __ns:=foo` |

*표 13. 명령행 인자의 대응*

ROS 1의 `__ip`, `__hostname`, `__master`에 해당하는 인자는 ROS 2에 없다 [31]. 모두 마스터와 관련된 설정이기 때문이다.

### 8.2 launch 파일

ROS 1의 launch 파일은 XML 하나였다. ROS 2의 launch 파일은 Python, XML, YAML로 쓸 수 있고, 세 형식은 같은 기능을 한다 [32]. 노드 여러 개를 함께 실행하는 단순한 경우에는 XML이나 YAML로 충분하고, 조건과 반복 같은 논리가 필요하면 Python이 가장 유연하다 [32]. 다음은 `hello_dsc`와 `controller`를 함께 실행하는 Python launch 파일이다. 공식 문서의 예 [32], [33]와 같은 구조이다.

```python
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='hello_ros',
            executable='hello_dsc',
            name='hello_dsc',
            parameters=[{'prefix': 'hello world'}],
        ),
        Node(
            package='hello_ros',
            executable='controller',
            name='controller',
        ),
    ])
```

같은 내용을 XML로 쓰면 다음과 같다 [32].

```xml
<launch>
  <node pkg="hello_ros" exec="hello_dsc" name="hello_dsc">
    <param name="prefix" value="hello world"/>
  </node>
  <node pkg="hello_ros" exec="controller" name="controller"/>
</launch>
```

- **`generate_launch_description()`:** Python launch 파일은 이 함수를 정의하고 `LaunchDescription`을 돌려주어야 한다. 파일 이름은 `ros2 launch`가 알아보도록 `launch.py`로 끝내며, `_launch.py`를 권한다 [32].
- **`executable` / `exec`:** 실행 파일 이름이다. ROS 1 XML의 `type` 속성 자리에 온다.
- **`parameters=[{...}]` / `<param>`:** 8.1절의 매개변수 처음 값을 준다.
- **`roscore`가 없다:** ROS 1의 `roslaunch`는 마스터가 없으면 마스터를 함께 띄웠지만, ROS 2에는 띄울 마스터가 없다.

launch 파일을 패키지에 넣어 설치하려면 `CMakeLists.txt`의 `ament_package()` 앞에 다음을 더하고, `package.xml`에 `<exec_depend>ros2launch</exec_depend>`를 더한다 [33], [34].

```cmake
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/)
```

```bash
ros2 launch hello_ros hello_launch.py
```

---

<br>

## 9. 명령행 도구와 시각화 도구

### 9.1 ros2 명령

ROS 1의 명령행 도구는 `rosnode`, `rostopic`, `rosmsg`처럼 따로 된 명령이었다(4주차 4절, 6주차 5.4절). ROS 2는 하위 명령을 가진 `ros2` 명령 하나로 모았다 [15].

| 일 | ROS 1 | ROS 2 |
|:-----|:-----|:-----|
| 마스터 실행 | `roscore` | 없다 |
| 노드 실행 | `rosrun <패키지> <노드>` | `ros2 run <패키지> <실행 파일>` |
| launch 실행 | `roslaunch <패키지> <파일>` | `ros2 launch <패키지> <파일>` |
| 노드 목록과 정보 | `rosnode list`, `rosnode info` | `ros2 node list`, `ros2 node info` |
| 토픽 목록, 내용, 빈도 | `rostopic list`, `echo`, `hz` | `ros2 topic list`, `echo`, `hz` |
| 토픽 발행 | `rostopic pub` | `ros2 topic pub` |
| 메시지 형식 보기 | `rosmsg show` | `ros2 interface show` |
| 서비스 | `rosservice list`, `call` | `ros2 service list`, `call` |
| 매개변수 | `rosparam list`, `get`, `set` | `ros2 param list`, `get`, `set` |
| 기록과 재생 | `rosbag record`, `play`, `info` | `ros2 bag record`, `play`, `info` |
| 패키지 만들기 | `catkin_create_pkg` | `ros2 pkg create` |
| 노드 그래프 | `rqt_graph` | `rqt_graph` |

*표 14. ROS 1과 ROS 2의 명령행 도구 대응*

`ros2`의 하위 명령에는 이 밖에도 액션을 다루는 `action`, 시스템을 점검하는 `doctor`, 멀티캐스트를 시험하는 `multicast`, 데몬을 다루는 `daemon`, 보안 파일을 만드는 `security` 등이 있다 [15]. 메시지, 서비스, 액션 형식을 모두 `ros2 interface`로 본다는 점도 다르다. 예를 들어 turtlesim의 속도 명령 형식은 `ros2 interface show geometry_msgs/msg/Twist`로 본다 [18]. 형식 이름에도 `msg` 폴더가 들어간다.

### 9.2 rosbag2

토픽을 기록하고 재생하는 도구는 `ros2 bag`이다 [35].

```bash
ros2 bag record -o subset /turtle1/cmd_vel /turtle1/pose
ros2 bag info subset
ros2 bag play subset
```

`-o`는 기록할 폴더의 이름이다. ROS 1의 백 파일은 `.bag` 파일 하나였지만, `ros2 bag`은 폴더 하나를 만들고 그 안에 `metadata.yaml`과 기록한 데이터 파일을 둔다 [35]. 데이터 파일의 기본 형식은 Iron부터 **MCAP** 이다. 그 전에는 SQLite3 데이터베이스였으며, SQLite3도 여전히 골라 쓸 수 있고 재생은 두 형식 모두 된다 [36]. MCAP는 ROS 1의 백 파일 형식에서 영향을 받아 만든 형식으로, SQLite3 형식에 없던 기능을 갖추고 성능도 더 낫다 [36]. `ros2 bag info`는 저장 형식(`Storage id: mcap`), 기간, 토픽별 메시지 수를 보여 준다 [35].

### 9.3 tf2, RViz2, rqt

- **tf2:** 여러 좌표계 사이의 관계를 시간에 따라 추적하는 변환 라이브러리이다. 좌표계의 관계를 시간에 따라 버퍼에 쌓은 트리 구조로 관리하여, 원하는 시각에 두 좌표계 사이로 점과 벡터를 변환해 준다 [37]. ROS 1의 tf2와 같은 개념이며, 9주차 2절의 좌표 변환과 Autoware의 `map`, `base_link` 같은 좌표계(10.3절)를 다루는 데 쓰인다.
- **RViz2:** ROS 1 RViz의 ROS 2 판으로, `ros2 run rviz2 rviz2`로 실행한다 [38].
- **rqt:** `rqt_graph` 같은 rqt 도구는 ROS 2에도 있으며, `ros2 run rqt_graph rqt_graph`로도 실행한다 [18].

---

<br>

## 10. 현재의 Autoware

### 10.1 Autoware Core와 Universe

2주차 1절에서 본 것처럼 Autoware Foundation은 Autoware.ai의 지원을 2022년 말에 끝내기로 2020년에 발표했고, Autoware.ai의 저장소는 보관(archive)되었다 [39]. 개발은 2022년부터 ROS 2 기반의 Autoware Core와 Universe로 옮겨졌다 [39].

현재 Autoware는 두 가지 생각으로 설명된다 [40].

- **마이크로오토노미(microautonomy) 구조:** 자율 주행을 하나의 거대한 덩어리가 아니라, 입력과 출력이 분명한 작은 모듈 여럿으로 나누어 조립한다. 예를 들어 기본 물체 검출기를 공사용 원뿔을 잘 찾는 신경망으로 바꾸어도, 뒤의 추적, 계획, 제어 모듈은 "물체"를 받을 뿐이므로 그대로 동작한다.
- **Core와 Universe 저장소 모델:** 아래 두 층으로 패키지를 나눈다.

> **용어 정의:** **Autoware Core** 는 Autoware Foundation이 관리하는 기반 패키지의 모음이다. 단위 시험, 코드 커버리지 기준, 더 엄격한 정적 분석, 지원하는 모든 ROS 배포판에서의 CI를 거치며, 안정된 플랫폼 역할을 한다 [40].

> **용어 정의:** **Autoware Universe** 는 개인, 기업, 연구 집단이 기여한 오픈 소스 패키지의 더 넓은 모음이다. 새로운 생각과 알고리즘을 빠르게 나누는 실험 공간 역할을 한다 [40].

의존성은 안쪽을 향한다. Universe는 Core에 의존하지만 Core는 Universe에 의존하지 않는다. Universe의 패키지가 충분히 성숙하고 안정되면 Core로 옮겨질 수 있다 [40]. 예를 들어 Autoware 2.1.0은 CUDA 기반 패키지를 Universe에서 빼내 새 저장소 `autoware_cuda`에 담아 Core로 옮겼다 [8]. 2주차 1절에서 본 Autoware.ai는 모듈 사이의 결합이 강해 고치기 어려웠다. 두 생각은 모듈의 인터페이스와 저장소의 경계를 분명히 하여 그런 결합을 줄이는 방향이다.

### 10.2 버전과 설치 환경

Autoware는 2\~3개월마다 릴리스를 내며, 2026년 5월에 1.8.0, 7월에 1.9.0, 10월에 2.0.0이 나왔고 [41], 이어서 2026년 11월 10일에 2.1.0이 [8], 12월 1일에 패치 릴리스 2.1.1이 나왔다 [9]. Autoware의 버전은 하위 저장소의 버전과 따로 매겨진다. 예를 들어 Autoware 2.0.0은 `autoware_core` 1.10.0을 쓰고 [41], 2.1.0은 1.10.0을 그대로 쓰며 [8], 2.1.1은 1.10.1로 올렸다 [9].

Autoware 2.0.0은 Ubuntu 22.04와 ROS 2 Humble, Ubuntu 24.04와 ROS 2 Jazzy를 공식 지원하며 [7], 2.1.0의 Docker 이미지도 같은 Humble과 Jazzy용으로 amd64와 arm64에 맞추어 만들어진다 [8]. 미리 만든 Docker 이미지로 설치하거나 소스에서 빌드할 수 있고, Autoware Core는 ROS 빌드 팜의 바이너리 패키지로도 설치할 수 있다. Universe까지 설치하면 Autoware의 전체 스택을, Core만 설치하면 필수 패키지만 쓴다 [7].

### 10.3 구성 요소와 Autoware.ai 노드의 대응

Autoware의 규칙 기반 스택은 일곱 개의 구성 요소(component)로 이루어진다 [42].

```mermaid
flowchart LR
    S["Sensing<br>센서 데이터"] --> P["Perception<br>물체, 신호등"]
    S --> L["Localization<br>자기 위치, 속도"]
    M["Map<br>포인트 클라우드 지도, 벡터 지도"] --> L
    M --> PL["Planning<br>경로, 궤적"]
    P --> PL
    L --> PL
    PL --> C["Control<br>조향, 속도 명령"]
    L --> C
    C --> V["Vehicle interface<br>차량별 명령"]
    V -- "차량 상태" --> L
```

*그림 5. Autoware를 이루는 일곱 구성 요소의 데이터 흐름*

2주차 3절과 3주차에서 본 Autoware.ai의 노드는 현재 Autoware의 구성 요소와 다음처럼 대응한다. 노드 하나가 패키지 하나로 바로 옮겨진 것은 아니며, 같은 역할을 하는 현재의 패키지를 짝지은 것이다.

| 역할 | Autoware.ai (이 과목) | 현재 Autoware | 근거 |
|:-----|:-----|:-----|:-----|
| 실행과 설정 | Runtime Manager (4주차 6절, 9주차 1절) | `autoware_launch`의 launch 파일, RViz 패널 | [43], [44] |
| 지도 정합 위치 인식 | `ndt_matching` (3주차 3절, 9주차 4절) | `autoware_ndt_scan_matcher` (Core) | [45] |
| 위치와 속도의 융합 | `ndt_matching`의 결과를 그대로 씀 (9주차 4절) | `autoware_ekf_localizer` (Core) | [45] |
| 경로 계획 | `waypoint_loader`, `lane_rule`, `lane_select` (2주차 3절) | 임무 계획 `autoware_mission_planner_universe`, 행동 계획 Behavior Path Planner | [46] |
| 속도 계획 | `velocity_set` (2주차 3절) | Behavior Velocity Planner, Motion Velocity Planner, Velocity Smoother | [46] |
| 경로 추종 | `pure_pursuit` (3주차 6절, 12주차 3절) | `autoware_trajectory_follower_node`: 횡방향 MPC(기본) 또는 pure pursuit, 종방향 PID | [47] |
| 명령 정리 | `twist_filter`, `twist_gate` (2주차 3절, 14주차 1절) | `autoware_vehicle_cmd_gate` | [47] |
| 차량과의 연결 | CAN 노드 (14주차 3절) | Vehicle interface: `autoware_raw_vehicle_cmd_converter`와 차량별 인터페이스 | [48] |
| 시뮬레이터 | `wf_simulator` (12주차 3절) | `autoware_simple_planning_simulator` | [43] |

*표 15. Autoware.ai의 노드와 현재 Autoware 패키지의 대응*

표 15를 구성 요소별로 읽는다.

1. **Localization:** 기본 설정은 NDT를 자세 추정기로, 자이로 오도메트리(`autoware_gyro_odometer`)를 속도 추정기로 쓰고, 확장 Kalman 필터(EKF)로 만든 `autoware_ekf_localizer`가 둘을 융합한다 [45]. 3주차 3절의 NDT 정합은 그대로 쓰이되, 결과를 속도 측정과 융합하는 단계가 더해졌다. 이 융합의 원리는 15장 7절에서 다룬다. 융합된 자세와 속도는 `/localization/kinematic_state` 토픽(`nav_msgs/msg/Odometry`)으로 나오고, EKF 위치 추정기가 `map`에서 `base_link`로의 tf를 발행한다 [45].
2. **Planning:** 임무 계획이 Lanelet2 벡터 지도 위에서 출발지에서 목적지까지의 경로(route)를 차선 ID로 구하고, 행동 계획이 차선 변경, 교차로 진입, 정지선 정지 같은 교통 규칙을 반영하며, 동작 계획이 승차감을 고려해 궤적을 만든다 [46]. 2주차 3절의 웨이포인트 파일 대신 지도 위의 목적지를 받는다는 점이 크게 다르다.
3. **Control:** 경로 추종기의 횡방향 제어기는 `lateral_controller_mode` launch 인자로 `mpc`(기본)와 `pure_pursuit` 가운데 고르고, 종방향 제어기는 PID이다 [47]. 11\~12주차에서 다룬 차량의 횡방향 운동 모델과 경로 추종의 원리가 이 제어기들의 바탕이다. 제어 명령은 `/control/command/control_cmd` 토픽의 `autoware_control_msgs/msg/Control` 메시지로, 횡방향(목표 조향각과 조향 속도)과 종방향(목표 속도, 가속도, 저크) 값을 담는다 [47].
4. **Vehicle interface:** 14주차의 CAN 노드는 `/vehicle_cmd`를 받아 차량의 CAN 프레임으로 바꾸었다. 현재 Autoware에서는 `autoware_raw_vehicle_cmd_converter`가 목표 가속도를 가속 페달과 브레이크 값으로(가속 맵과 브레이크 맵), 목표 조향을 조향 명령으로 바꾸고, 차량별 인터페이스 노드(예: `pacmod_interface`)가 차량의 구동 장치와 통신한다 [48]. 차량 고유의 프로토콜을 다루는 마지막 노드를 차량마다 만든다는 점은 14주차와 같다.

> **참고:** **Architecture 2.0.** Autoware 2.0.0은 규칙 기반 계획 옆에 학습 기반 계획을 더한 Architecture 2.0을 도입했다. 생성기(generator)가 후보 궤적을 만들고 선택기(selector)가 후보를 검사해 하나를 고르는 구조이며, 규칙 기반 계획 스택은 생성기 가운데 하나가 된다. 2.0.0에서도 기본 스택은 규칙 기반 스택이다 [49].

### 10.4 계획 시뮬레이터

12주차 3절에서는 `wf_simulator`로 차량 없이 Autoware.ai의 경로 추종을 시험했다. 현재 Autoware에서 같은 역할을 하는 것이 **계획 시뮬레이션(planning simulation)** 이다. 센서, 인식, 위치 인식은 시뮬레이션하지 않고, 계획과 제어 구성 요소를 시험한다 [50]. 샘플 지도를 받은 뒤 다음 명령으로 실행한다 [51].

```bash
source ~/autoware/install/setup.bash
ros2 launch autoware_launch planning_simulator.launch.xml \
  map_path:=$HOME/autoware_data/maps/sample-map-planning \
  vehicle_model:=sample_vehicle sensor_model:=sample_sensor_kit
```

`map_path`에는 `~` 대신 `$HOME`을 써야 한다. `~`를 쓰면 지도를 읽지 못한다 [51]. RViz2가 열리면 다음 순서로 차선 주행을 시험한다 [44].

1. 도구 모음의 `2D Pose Estimate`(단축키 `P`)를 누르고 지도에서 차량의 처음 위치와 방향을 끌어 정한다. 방향은 차선의 진행 방향과 같아야 한다.
2. `2D Goal Pose`(단축키 `G`)로 목표 위치와 방향을 정한다. 제대로 정하면 처음 위치에서 목표까지의 계획된 경로가 보인다.
3. `AutowareStatePanel`의 `Auto` 버튼을 누르면 차량이 출발한다. 같은 일을 AD API의 서비스 호출로도 할 수 있다. AD API는 운행 관리 시스템처럼 Autoware 바깥의 시스템이 Autoware의 기능을 쓰는 외부 인터페이스이다 [40].

```bash
ros2 service call /api/operation_mode/change_to_autonomous \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode {}
```

안전을 위해 기본 최고 속도는 15 km/h로 제한되어 있으며, 계획 설정 파일의 `max_vel` 매개변수로 바꾼다 [51]. 9주차 1절에서 Runtime Manager의 버튼으로 하던 일이 launch 인자, RViz2 패널, AD API의 서비스로 나뉘었다고 볼 수 있다.

---

<br>

## 개념 적용

**T/F 점검:**

| 문장 | 판단과 근거 |
|:-----|:------------|
| ROS 2에서도 노드를 실행하기 전에 `roscore`에 해당하는 프로그램을 먼저 실행해야 한다. | **F.** ROS 2에는 마스터가 없고, 노드는 같은 도메인의 노드와 탐색으로 서로를 찾는다. |
| 두 PC의 노드가 서로 보이지 않으면 먼저 두 PC의 `ROS_DOMAIN_ID`가 같은지 확인한다. | **T.** 같은 도메인 ID를 가진 노드끼리만 서로를 찾는다. 정하지 않으면 둘 다 0이다. |
| 퍼블리셔가 reliable이고 서브스크라이버가 best effort이면 연결되지 않는다. | **F.** 제공(reliable)이 요청(best effort)보다 엄격하므로 연결된다. 연결되지 않는 것은 반대의 짝이다. |
| `rclcpp::spin(node)`은 멀티스레드 실행기로 콜백을 처리한다. | **F.** `rclcpp::spin`은 단일 스레드 실행기를 쓴다. |
| 멀티스레드 실행기를 써도 콜백 그룹을 정하지 않은 한 노드의 콜백은 동시에 실행되지 않는다. | **T.** 그룹을 정하지 않은 콜백은 모두 상호 배제인 기본 콜백 그룹에 들어간다. |
| `colcon build`가 끝나면 `devel/setup.bash`를 불러온다. | **F.** colcon 작업 공간에는 `devel`이 없고 `install/setup.bash`를 불러온다. |
| ROS 2에서 매개변수는 노드가 종료되어도 남아 있다. | **F.** 매개변수는 노드마다 있으며 노드가 살아 있는 동안만 존재한다. |
| 2026년 12월 현재 최신 마이너 버전인 Autoware 2.1은 ROS 2 Jazzy에서 쓸 수 있다. | **T.** 2.1.0은 Docker 이미지를 Jazzy와 Humble용으로 만들며, 이 둘은 2.0.0이 Ubuntu 24.04와 22.04에서 공식 지원하는 배포판이다. |

---

<br>

## 요약

| 개념 | 핵심 요약 |
|:--------|:------------|
| ROS 2로 옮기는 이유 | ROS 1은 Noetic을 끝으로 2025년 5월에 지원이 끝났다. ROS 2는 여러 로봇, 임베디드, 실시간, 불안정한 네트워크, 제품 환경을 목표로 DDS 위에 새로 만들었다. |
| 배포판 | 짝수 해의 LTS는 약 5년, 홀수 해의 배포판은 1.5년 지원된다. 2026년 12월 기준 Humble(22.04), Jazzy(24.04), Lyrical(26.04)이 지원 중이다. |
| DDS와 RMW | 통신은 DDS 구현이 RTPS로 하고, `rmw` 인터페이스가 구현을 감싸며 `RMW_IMPLEMENTATION`으로 바꾼다. 기본은 Fast DDS이다. |
| 탐색 | 노드가 같은 도메인에 시작, 주기적 재알림, 종료를 알리고 QoS가 호환되는 노드와 연결한다. 마스터와 `roscore`가 없다. |
| ROS_DOMAIN_ID | 같은 값의 노드끼리 통신하며 기본값은 0이다. 도메인 $d$의 멀티캐스트 포트는 $7400 + 250d$부터이고, Linux에서 안전한 값은 0\~101이다. |
| QoS | 이력, 깊이, 신뢰성, 지속성 등의 정책을 퍼블리셔와 서브스크라이버마다 정한다. 기본 프로필은 keep last 10, reliable, volatile이다. |
| 호환 규칙 | 제공이 요청보다 같거나 엄격해야 연결된다. best effort 퍼블리셔와 reliable 서브스크라이버, volatile 퍼블리셔와 transient local 서브스크라이버는 연결되지 않는다. |
| colcon과 ament | `colcon build`로 빌드하고 `install/setup.bash`를 불러온다. `devel`이 없고, `package.xml` 형식 3과 `ament_package()`를 쓴다. |
| rclcpp 노드 | `rclcpp::Node`를 상속한 클래스에서 `create_publisher`, `create_subscription`, `create_wall_timer`를 쓰고 `rclcpp::spin`으로 콜백을 처리한다. |
| 실행기와 콜백 그룹 | 실행기가 콜백을 실행하며, 멀티스레드 실행기와 서로 다른 콜백 그룹으로 콜백을 병렬로 돌린다. 기본 콜백 그룹은 상호 배제이다. |
| 매개변수와 launch | 매개변수는 노드마다 선언하고 `--ros-args -p`, `ros2 param`으로 다룬다. launch 파일은 Python, XML, YAML로 쓰고 `ros2 launch`로 실행한다. |
| 명령행 도구 | `ros2 node`, `ros2 topic`, `ros2 interface`, `ros2 param`, `ros2 bag` 등 `ros2` 하나의 하위 명령으로 모였다. rosbag2의 기본 저장 형식은 MCAP이다. |
| 현재의 Autoware | Core(안정된 기반)와 Universe(넓은 기여)로 나뉜다. 2.0.0은 Humble과 Jazzy를 공식 지원하고, 2.1.0도 같은 두 배포판용 이미지를 만들며, 최신 릴리스는 2.1.1(2026년 12월)이다. NDT 정합, pure pursuit 같은 원리는 Localization, Control 구성 요소 안에서 계속 쓰인다. |

---

<br>

## 점검 문제

1. **배포판 고르기:** Ubuntu 24.04를 설치한 새 PC에서 Autoware를 쓰려고 한다. 2026년 12월 기준으로 어떤 ROS 2 배포판을 설치해야 하는지 고르고, Kilted와 Lyrical을 고르지 않는 이유를 쓰라.

   <details>
   <summary>정답</summary>

   Jazzy를 설치한다. Jazzy는 Ubuntu 24.04를 1등급으로 지원하는 LTS 배포판으로 2029년 5월까지 지원되고, Autoware 2.0.0이 공식 지원하고 2.1.0이 Docker 이미지를 만드는 두 조합(22.04와 Humble, 24.04와 Jazzy) 가운데 하나이다. Kilted도 Ubuntu 24.04를 대상으로 하지만 비LTS 배포판이라 2026-11-30에 지원이 이미 끝났다. Lyrical은 지원 기간이 2031년 5월까지로 가장 길지만 1등급 플랫폼이 Ubuntu 26.04이고, Autoware 2.0.0의 지원 목록에도, 2.1.0의 이미지 대상에도 없다.

   </details>

2. **마스터와 탐색:** ROS 1 시스템에서 노드들이 통신하는 도중에 `roscore`를 끝내고 새 서브스크라이버 노드를 실행하면 어떻게 되는가? 같은 상황이 ROS 2에서 생기지 않는 이유를 함께 설명하라.

   <details>
   <summary>정답</summary>

   ROS 1에서는 이미 맺어진 연결의 메시지는 노드끼리 직접 주고받으므로 한동안 계속 오가지만, 새 서브스크라이버는 마스터에 자신을 등록하고 퍼블리셔의 주소를 받는 단계(1주차 3.3절의 2\~4단계)를 거칠 수 없어 연결을 맺지 못한다. ROS 2에는 연결 정보를 한곳에 모아 두는 마스터가 없다. 새 노드는 같은 도메인의 노드들에게 시작을 알리고 응답을 받아 스스로 연결을 맺으므로, 멈추어서 새 연결을 막을 중심 노드가 없다.

   </details>

3. **도메인 ID와 포트:** 한 실험실에서 두 로봇 팀이 같은 네트워크를 쓴다. A 팀은 도메인 3, B 팀은 도메인 4를 쓰기로 했다. 각 도메인의 멀티캐스트 포트와 A 팀 PC에서 처음 실행한 ROS 2 프로세스의 유니캐스트 포트를 구하라.

   <details>
   <summary>정답</summary>

   도메인 $d$의 멀티캐스트 포트는 $7400 + 250d$와 그다음 번호이다. 도메인 3은 $7400 + 750 = 8150$이므로 8150과 8151, 도메인 4는 $7400 + 1000 = 8400$이므로 8400과 8401이다. A 팀 PC의 첫 프로세스는 0번 참여자이므로 유니캐스트 포트는 $7410 + 750 + 0 = 8160$과 8161이다. 두 팀의 포트가 다르므로 서로의 노드를 찾지 않는다.

   </details>

4. **QoS 호환 판정:** 다음 짝마다 연결되는지, 연결되면 늦게 연결된 서브스크라이버가 이전 메시지를 받는지 판정하라. (a) 퍼블리셔 reliable과 volatile, 서브스크라이버 best effort와 volatile (b) 퍼블리셔 best effort와 transient local, 서브스크라이버 best effort와 transient local (c) 퍼블리셔 reliable과 volatile, 서브스크라이버 reliable과 transient local

   <details>
   <summary>정답</summary>

   (a) 신뢰성은 제공 reliable이 요청 best effort보다 엄격하므로 호환되고, 지속성은 둘 다 volatile이므로 호환된다. 연결되며 새 메시지만 받는다. (b) 신뢰성은 둘 다 best effort, 지속성은 둘 다 transient local이므로 연결되고, 퍼블리셔가 보관한 이전 메시지도 받는다. (c) 신뢰성은 호환되지만 지속성은 서브스크라이버가 transient local을 요청하는데 퍼블리셔가 volatile을 제공하므로 호환되지 않는다. 정책 하나라도 호환되지 않으면 연결되지 않으므로 연결되지 않는다.

   </details>

5. **연결되지 않는 LiDAR 토픽:** 다음 서브스크라이버가 센서 데이터 프로필로 발행되는 `/points` 토픽의 메시지를 받지 못한다. 원인과 고치는 방법을 쓰라.

   ```cpp
   sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
     "/points", 10, callback);
   ```

   <details>
   <summary>정답</summary>

   정수 10만 준 QoS는 기본 프로필이므로 서브스크라이버가 reliable을 요청한다. 퍼블리셔는 센서 데이터 프로필로 best effort를 제공하므로, 제공이 요청보다 느슨해 연결되지 않는다. 서브스크라이버의 QoS를 `rclcpp::SensorDataQoS()`로 바꾸어 best effort를 요청하게 하면 연결된다. `ros2 topic info /points --verbose`로 양쪽의 QoS를 비교해 원인을 확인할 수 있다.

   </details>

6. **catkin에서 colcon으로:** 5주차의 `CMakeLists.txt`에 있던 다음 줄을 ROS 2의 ament_cmake에 맞게 고쳐 쓰라.

   ```cmake
   find_package(catkin REQUIRED COMPONENTS roscpp std_msgs)
   catkin_package()
   target_link_libraries(hello_dsc ${catkin_LIBRARIES})
   ```

   <details>
   <summary>정답</summary>

   ```cmake
   find_package(ament_cmake REQUIRED)
   find_package(rclcpp REQUIRED)
   find_package(std_msgs REQUIRED)
   target_link_libraries(hello_dsc PUBLIC
     rclcpp::rclcpp ${std_msgs_TARGETS})
   install(TARGETS hello_dsc DESTINATION lib/${PROJECT_NAME})
   ament_package()
   ```

   `find_package(catkin REQUIRED COMPONENTS ...)`는 패키지마다 `find_package`로 나누고, roscpp는 rclcpp로 바꾼다. 링크는 CMake 타깃으로 하고, 메시지 패키지는 `${std_msgs_TARGETS}`를 쓴다. `catkin_package()` 대신 파일 끝에 `ament_package()`를 둔다. ROS 2에는 `devel` 공간이 없으므로 `install(TARGETS ...)`로 실행 파일을 설치해야 `ros2 run`이 찾는다.

   </details>

7. **반복문에서 타이머로:** 5주차의 `while (ros::ok())` 반복문과 `ros::Rate loop_rate(10)`으로 쓴 퍼블리셔를 6.1절의 rclcpp 노드로 옮길 때, 반복문, `loop_rate.sleep()`, `ros::spinOnce()`는 각각 무엇으로 바뀌는가?

   <details>
   <summary>정답</summary>

   반복문의 몸체는 타이머 콜백 `on_timer`가 되고, 반복은 `rclcpp::spin`이 타이머를 처리하는 것으로 바뀐다. 0.1초의 주기를 맞추던 `loop_rate.sleep()`은 `create_wall_timer(100ms, ...)`의 주기가 대신한다. 도착한 콜백을 처리하던 `ros::spinOnce()`는 `rclcpp::spin`이 타이머와 구독의 콜백을 함께 처리하므로 따로 부르지 않는다.

   </details>

8. **콜백 그룹과 데이터 경쟁:** 7.3절의 코드에서 `group_2_`를 쓰지 않고 두 타이머를 모두 `group_1_`에 넣으면 실행 방식과 뮤텍스의 필요성은 어떻게 바뀌는가?

   <details>
   <summary>정답</summary>

   두 타이머가 같은 상호 배제 그룹에 들어가므로, 멀티스레드 실행기를 써도 두 콜백은 동시에 실행되지 않는다. 그래서 `thread_num_test_`를 두 콜백이 동시에 읽고 쓰는 일이 없어 뮤텍스는 필요 없다(있어도 틀리지는 않는다). 대신 1 Hz 콜백이 오래 걸리면 10 Hz 콜백이 그동안 기다리므로 10 Hz 주기가 밀릴 수 있다. 7주차 5.2절의 `ros::Timer`와 `ros::spin` 구성과 같은 동작이다.

   </details>

9. **명령행 인자:** ROS 1에서 `rosrun hello_ros hello_dsc __name:=hello2`로 이름을 바꾸어 실행하던 노드를, ROS 2에서 이름을 `hello2`로, 매개변수 `prefix`를 `hi`로 주어 실행하는 명령을 쓰라.

   <details>
   <summary>정답</summary>

   `ros2 run hello_ros hello_dsc --ros-args -r __node:=hello2 -p prefix:=hi`이다. ROS 2의 인자는 `--ros-args` 뒤에 두며, 노드 이름은 `-r` 플래그와 `__node`로, 매개변수는 `-p` 플래그로 준다.

   </details>

10. **Autoware.ai와 현재 Autoware:** 3주차의 `ndt_matching`, 12주차의 `pure_pursuit`, 14주차의 CAN 노드가 하던 일은 현재 Autoware의 어느 구성 요소와 패키지가 맡는가?

    <details>
    <summary>정답</summary>

    `ndt_matching`의 지도 정합은 Localization 구성 요소의 `autoware_ndt_scan_matcher`가 맡고, 그 결과는 `autoware_ekf_localizer`에서 자이로 오도메트리의 속도와 융합된다. `pure_pursuit`의 경로 추종은 Control 구성 요소의 `autoware_trajectory_follower_node`가 맡으며, 횡방향 제어기로 MPC(기본) 대신 pure pursuit을 고를 수 있고 종방향은 PID가 맡는다. CAN 노드의 일은 Vehicle interface 구성 요소가 맡는다. `autoware_raw_vehicle_cmd_converter`가 제어 명령을 페달과 조향 값으로 바꾸고, 차량별 인터페이스 노드가 차량과 통신한다.

    </details>

---

<br>

## 참고 문헌

1. B. Gerkey, "Why ROS 2?," ROS 2 Design. https://design.ros2.org/articles/why_ros2.html
2. Open Robotics, "ROS 2 Security," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Security.html
3. Open Robotics, "Distributions," ROS 2 Documentation: Rolling. https://docs.ros.org/en/rolling/Releases.html
4. M. Arguedas *et al.*, "REP 2000: ROS 2 Releases and Target Platforms," ROS Enhancement Proposals. https://github.com/ros-infrastructure/rep/blob/master/rep-2000.rst
5. Open Robotics, "Lyrical Luth Supported Platforms," ROS 2 Documentation: Rolling. https://docs.ros.org/en/rolling/Releases/lyrical/supported-platforms.html
6. Open Robotics, "Lyrical Luth (codename 'lyrical'; May, 2026)," ROS 2 Documentation: Rolling. https://docs.ros.org/en/rolling/Releases/Release-Lyrical-Luth.html
7. Autoware Foundation, "Installation," Autoware Documentation. https://github.com/autowarefoundation/autoware-documentation/blob/main/docs/installation/index.md
8. Autoware Foundation, "Release 2.1.0," GitHub repository autowarefoundation/autoware, Nov. 10, 2026. https://github.com/autowarefoundation/autoware/releases/tag/2.1.0
9. Autoware Foundation, "Release 2.1.1," GitHub repository autowarefoundation/autoware, Dec. 1, 2026. https://github.com/autowarefoundation/autoware/releases/tag/2.1.1
10. Open Robotics, "Different ROS 2 middleware vendors," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Different-Middleware-Vendors.html
11. Open Robotics, "Client libraries," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Concepts/Basic/About-Client-Libraries.html
12. Open Robotics, "Working with multiple ROS 2 middleware implementations," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/How-To-Guides/Working-with-multiple-RMW-implementations.html
13. Open Robotics, "Discovery," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Concepts/Basic/About-Discovery.html
14. Open Robotics, "The ROS_DOMAIN_ID," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Domain-ID.html
15. Open Robotics, "Introspection with command line tools," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Concepts/Basic/About-Command-Line-Tools.html
16. Open Robotics, "Quality of Service settings," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html
17. Open Robotics, "Executors," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Executors.html
18. Open Robotics, "Understanding topics," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Topics/Understanding-ROS2-Topics.html
19. Open Robotics, "Using colcon to build packages," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html
20. Open Robotics, "Creating a package," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Creating-Your-First-ROS2-Package.html
21. Open Robotics, "Creating a workspace," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Creating-A-Workspace/Creating-A-Workspace.html
22. Open Robotics, "Migrating C++ Packages Reference," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/How-To-Guides/Migrating-from-ROS1/Migrating-CPP-Packages.html
23. Open Robotics, "Writing a simple publisher and subscriber (C++)," ROS 2 Documentation: Rolling. https://docs.ros.org/en/rolling/ROS-Framework/client-libraries/Working-with-Client-Libraries/Writing-A-Simple-Cpp-Publisher-And-Subscriber.html
24. Open Robotics, "Writing a simple publisher and subscriber (C++)," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Publisher-And-Subscriber.html
25. Open Robotics, "Kilted Kaiju (codename 'kilted'; May, 2025)," ROS 2 Documentation: Rolling. https://docs.ros.org/en/rolling/Releases/Release-Kilted-Kaiju.html
26. Open Robotics, "Migrating a C++ Package Example," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/How-To-Guides/Migrating-from-ROS1/Migrating-CPP-Package-Example.html
27. Open Robotics, "Understanding nodes," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Nodes/Understanding-ROS2-Nodes.html
28. Open Robotics, "Using Callback Groups," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/How-To-Guides/Using-callback-groups.html
29. Open Robotics, "Parameters," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Concepts/Basic/About-Parameters.html
30. Open Robotics, "Using parameters in a class (C++)," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Using-Parameters-In-A-Class-CPP.html
31. Open Robotics, "Migrating Scripts," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/How-To-Guides/Migrating-from-ROS1/Migrating-Scripts.html
32. Open Robotics, "Using XML, YAML, and Python for ROS 2 Launch Files," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/How-To-Guides/Launch-file-different-formats.html
33. Open Robotics, "Creating a launch file," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Launch/Creating-Launch-Files.html
34. Open Robotics, "Integrating launch files into ROS 2 packages," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Launch/Launch-system.html
35. Open Robotics, "Recording and playing back data," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Tutorials/Beginner-CLI-Tools/Recording-And-Playing-Back-Data/Recording-And-Playing-Back-Data.html
36. Open Robotics, "Iron Irwini (iron)," ROS 2 Documentation: Rolling. https://docs.ros.org/en/rolling/Releases/Release-Iron-Irwini.html
37. Open Robotics, "Tf2," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Tf2.html
38. Open Robotics, "RViz User Guide," ROS 2 Documentation: Jazzy. https://docs.ros.org/en/jazzy/Tutorials/Intermediate/RViz/RViz-User-Guide/RViz-User-Guide.html
39. Autoware Foundation, "Autoware.AI," GitHub repository (archived). https://github.com/autowarefoundation/autoware_ai
40. Autoware Foundation, "Autoware concepts," Autoware Documentation. https://docs.autoware.org/main/design/autoware-concepts/
41. Autoware Foundation, "Versioning and the release process," Autoware Documentation. https://github.com/autowarefoundation/autoware-documentation/blob/main/docs/design/versioning-and-release.md
42. Autoware Foundation, "Architecture 1.0," Autoware Documentation. https://github.com/autowarefoundation/autoware-documentation/blob/main/docs/design/autoware-architecture-v1/index.md
43. Autoware Foundation, "Repository structure," Autoware Documentation. https://github.com/autowarefoundation/autoware-documentation/blob/main/docs/design/repository-structure.md
44. Autoware Foundation, "Lane driving scenario," Autoware Documentation. https://github.com/autowarefoundation/autoware-documentation/blob/main/docs/simulation/planning-simulation/lane-driving.md
45. Autoware Foundation, "Localization component design," Autoware Documentation. https://github.com/autowarefoundation/autoware-documentation/blob/main/docs/design/autoware-architecture-v1/components/localization/index.md
46. Autoware Foundation, "Planning component design," Autoware Documentation. https://github.com/autowarefoundation/autoware-documentation/blob/main/docs/design/autoware-architecture-v1/components/planning/index.md
47. Autoware Foundation, "Control component design," Autoware Documentation. https://github.com/autowarefoundation/autoware-documentation/blob/main/docs/design/autoware-architecture-v1/components/control/index.md
48. Autoware Foundation, "Vehicle interface design," Autoware Documentation. https://github.com/autowarefoundation/autoware-documentation/blob/main/docs/design/autoware-architecture-v1/components/vehicle/index.md
49. Autoware Foundation, "Architecture 2.0," Autoware Documentation. https://github.com/autowarefoundation/autoware-documentation/blob/main/docs/design/autoware-architecture-v2/index.md
50. Autoware Foundation, "Simulation," Autoware Documentation. https://github.com/autowarefoundation/autoware-documentation/blob/main/docs/simulation/index.md
51. Autoware Foundation, "Planning simulation," Autoware Documentation. https://github.com/autowarefoundation/autoware-documentation/blob/main/docs/simulation/planning-simulation/index.md

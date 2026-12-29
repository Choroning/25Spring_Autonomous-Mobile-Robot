# 강의 정보

[레포지토리 안내](README.ko.md) | [English](Course-Information.md) | [한국어](Course-Information.ko.md)

> **최종 수정일:** 2026-12-29

## 목차

- [1. 교수자 및 연구실](#1-교수자-및-연구실)
- [2. 수업 일정 및 형식](#2-수업-일정-및-형식)
- [3. 평가](#3-평가)
- [4. 수업 운영 규정](#4-수업-운영-규정)
- [5. 주차별 계획 및 진도](#5-주차별-계획-및-진도)
- [6. 참고 자료](#6-참고-자료)

---

<br>

## 1. 교수자 및 연구실

- **교수자:** 송영은 교수 (Prof. Youngeun Song)
- **면담 시간:** 교수실은 산학협력관 411호입니다.

---

<br>

## 2. 수업 일정 및 형식

- **교과목 개요:** 로봇 운행 시스템의 구조를 학습하고, 이를 이동 로봇에 적용하는 과정에서 이론과 실습을 통해 모빌리티 관련 하드웨어와 소프트웨어 시스템을 학습합니다. 실내외 환경에 맞는 이동 로봇과 차량 시스템의 제어 방법을 배우며, 실제 개발에서 많이 쓰이는 ROS 등을 활용한 실습을 포함합니다. 1주차 자료가 소개한 학기 전체의 학습 범위는 [1주차 강의 노트](Lecture-Notes/Week01_Mobile-Robot-Trends-and-ROS/Concepts_Lecture.ko.md#11-이동-로봇-운행-시스템의-학습-범위)의 1.1절에 있습니다.
- **이수구분:** 전공선택
- **개설학과:** 미래모빌리티학과. DSC 공유대학의 공유 과목으로, 자율주행시스템전공의 `DSC-211013`으로도 개설되었습니다.
- **수강 대상:** 4학년
- **선수 과목:** 프로그래밍(Python, C, C++)
- **학점:** 3학점 (주 3시간)
- **수업 시간:** 금요일 11교시
- **강의실:** 가속기ICT융합관 324호
- **수업 형식:** 비대면 수업(이론 강의와 발표)과 대면 수업(실험과 실습)을 병행하며, 대면 수업의 일시는 수업을 시작할 때 학생들과 협의해 정합니다. 수업 방법의 비율은 강의 80%, 실험과 실습 10%, 발표 10%입니다. 실습 환경은 Ubuntu 18.04(USB 설치 또는 VirtualBox 가상 머신), ROS Melodic, Visual Studio Code, Qt 5.12.12, Autoware.ai 1.14.0입니다.

---

<br>

## 3. 평가

| 항목 | 비율 |
|:-----|-----:|
| 과제 | 20% |
| 중간고사 | 30% |
| 기말고사 | 30% |
| 출석/참여 | 20% |

- **성적:** 평가 점수는 공개합니다.
- **과제:** 로봇 운행 시스템 실습 내용과 자율 주행 시스템 설계안을 다루며, 과제는 수업 시간에 공지합니다.
- **중간고사:** 시험 대신 ROS 노드 구현 과정을 설명하는 영상과 구현 결과물을 제출하는 대체 레포트로 진행했습니다.
- **기말고사:** 15주차에 공유대학 LMS에서 온라인 시험으로 치렀으며, 객관식 14문항과 서술형 11문항으로 구성되었습니다.
- **기말고사 범위:** `9주차_1 Autoware Quick Start`부터 `14주차_3 Autoware ROS Node`까지입니다. 강의 노트로는 9\~14주차에 해당합니다.

---

<br>

## 4. 수업 운영 규정

- **출석:** 출석을 확인합니다.

---

<br>

## 5. 주차별 계획 및 진도

| 주차 | 수업일 (금) | 계획된 주제 | 진행한 강의자료 |
|:-----|:-----|:-----|:-----|
| 1주차 | 3/7 | 이동 로봇 최근 동향 및 소개 | 01-01차시 이동 로봇 최근 동향 및 소개<br>01-02차시 ROS 개념 및 소개<br>01-03차시 ROS 개발 환경 및 방법 |
| 2주차 | 3/14 | 자율주행 SW 개발 소개 | 02-1차시 Autoware 구성 소개<br>02-2차시 ROS Autoware Node 개발<br>02-3차시 Autoware 구성 기술 요소별 소개 |
| 3주차 | 3/21 | Localization 및 Path Planning | 3주차_1_2차시<br>3주차_3차시 |
| 4주차 | 3/28 | 리눅스 및 ROS 설치 | 4주차_1<br>4주차_2<br>4주차_3 |
| 5주차 | 4/4 | Autoware 설치 및 테스트 | 5주차_1<br>5주차_2 ROS Autoware Node 개발 및 실습<br>5주차_3 ROS Autoware Node 개발 및 실습 |
| 6주차 | 4/11 | ROS Node 간 메시지 송수신 | 6주차_1 ROS Autoware Node 노드 간 메시지 송/수신 1<br>6주차_2 ROS Autoware Node 노드 간 메시지 송/수신 2<br>6주차_3 ROS Autoware Node 노드 간 메시지 송/수신 2 |
| 7주차 | 4/18 | ROS Node 멀티쓰레드 | 7주차_1 ROS Autoware Node 멀티쓰레드 활용 노드 간 메시지<br>7주차_2 ROS Autoware Node 멀티쓰레드 활용 노드 간 메시지<br>7주차_3 ROS Autoware Node 멀티쓰레드 활용 노드 간 메시지 |
| 8주차 | 4/25 | 중간고사 | 중간고사 대체 레포트 (마감 5/3) |
| 9주차 | 5/2 | 맵핑 및 위치인식 | 9주차_1 Autoware Quick Start<br>9주차_2 Autoware Map building<br>9주차_3 Autoware Localization |
| 10주차 | 5/9 | Path Planning | 10주차_1 Autoware Path Planning<br>10주차_2 Autoware Path Planning<br>10주차_3 Autoware Path Planning |
| 11주차 | 5/16 | 횡방향 제어기 1 | 11주차_1 자율주행차 횡방향 제어기<br>11주차_2 자율주행차 횡방향 제어기<br>11주차_3 자율주행차 횡방향 제어기 |
| 12주차 | 5/23 | 횡방향 제어기 2 | 12주차_1 자율주행차 횡방향 제어기<br>12주차_2 자율주행차 횡방향 제어기<br>12주차_3 Autoware 활용 Simulation |
| 13주차 | 5/30 | 자율주행 센서 | 13주차_1 자율주행을 위한 Sensors<br>13주차_2 Control Area Network (CAN) BUS<br>13주차_3 Control Area Network (CAN) BUS |
| 14주차 | 6/6 | ROS CAN 통신 노드 및 구현 | 14주차_1 Autoware CAN Node<br>14주차_2 Autoware ROS Node<br>14주차_3 Autoware ROS Node |
| 15주차 | 6/13 | 기말고사 | 기말고사 |

`Ch15`와 `Ch16`은 수업에서 다루지 않은 주제(확률적 상태 추정, ROS 2와 현재의 Autoware)를 보충한 단원이므로, 위 진도 표의 어느 주차에도 대응하지 않습니다.

---

<br>

## 6. 참고 자료

| 유형 | 내용 |
|:-----|:-----|
| 강의자료 | 교수자가 제공한 슬라이드(수업 유인물)와 실습 자료(ROS Melodic 설치 스크립트, Autoware 데모용 Moriyama 샘플 데이터, ROS 노드 예제 코드) |
| 참고 도서 | R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York, NY, USA: Springer, 2012. |
| 참고 문헌 | L. C. Chen, S. H. Huang, and B. H. Huang, "Precise 6DOF Localization of Robot End Effectors Using 3D Vision and Registration without Referencing Targets," in *Vision Sensors - Recent Advances*, F. J. Gallegos-Funes, Ed. London, U.K.: IntechOpen, 2022, doi: 10.5772/intechopen.107968. |
| 온라인 자료 | Autoware(<https://www.autoware.org>), TIER IV MapTools(<https://tools.tier4.jp>), ROS Wiki(<https://wiki.ros.org>), Point Cloud Library(<https://pointclouds.org>), PathFinding.js(<https://qiao.github.io/PathFinding.js/visual/>), Kvaser(<https://www.kvaser.com>) |
| 보충 단원 참고 자료 | 15장: G. Welch and G. Bishop, "An introduction to the Kalman filter," Univ. North Carolina at Chapel Hill, Tech. Rep. TR 95-041, 2004; F. Dellaert, D. Fox, W. Burgard, and S. Thrun, "Monte Carlo localization for mobile robots," in *Proc. IEEE ICRA*, vol. 2, 1999, pp. 1322-1328; G. Grisetti, R. Kümmerle, C. Stachniss, and W. Burgard, "A tutorial on graph-based SLAM," *IEEE Intell. Transp. Syst. Mag.*, 2010; MIT Robotics: Science and Systems의 위치 인식 실습(<https://github.com/mit-rss/localization>). 16장: ROS 2 Documentation(<https://docs.ros.org/en/jazzy/>), ROS 2 Design(<https://design.ros2.org>), Autoware Documentation(<https://docs.autoware.org>). 교과 구성 참고: Stanford AA 274A(<https://stanfordasl.github.io/PoRA-I/aa274a_aut2627>), CMU 16-362(<https://mral-cmu.github.io/schedule>). 보충 상자: ROS 2 Documentation(1주차, 4주차), The RRT Page(<https://lavalle.pl/rrt/>, 10주차), Autoware Universe Documentation(<https://autowarefoundation.github.io/autoware_universe/>, 12주차), CiA CAN Knowledge(<https://www.can-cia.org/can-knowledge/>, 13주차) |

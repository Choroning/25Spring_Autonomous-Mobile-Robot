# Course Information

[Repository Guide](README.md) | [English](Course-Information.md) | [한국어](Course-Information.ko.md)

> **Last Updated:** 2026-12-20

## Table of Contents

- [1. Instructor and Research Lab](#1-instructor-and-research-lab)
- [2. Schedule and Class Format](#2-schedule-and-class-format)
- [3. Assessment](#3-assessment)
- [4. Course Policies](#4-course-policies)
- [5. Weekly Plan and Progress](#5-weekly-plan-and-progress)
- [6. References](#6-references)

---

<br>

## 1. Instructor and Research Lab

- **Instructor:** Prof. Youngeun Song (송영은)
- **Office Hours:** The professor's office is Room 411, Industry-Academic Cooperation Building.

---

<br>

## 2. Schedule and Class Format

- **Course Description:** Students learn the structure of robot navigation systems and, in the process of applying it to mobile robots, learn mobility-related hardware and software systems through theory and practice. The course covers the control methods of mobile robots and vehicle systems suited to indoor and outdoor environments and includes lab exercises using ROS and other tools widely used in real development. The scope of the whole semester introduced in the week 1 material is in Section 1.1 of the [Week 1 lecture notes](Lecture-Notes/Week01_Mobile-Robot-Trends-and-ROS/Concepts_Lecture.md#11-scope-of-mobile-robot-navigation-systems).
- **Course Type:** Major Elective
- **Department:** Department of Autonomous Mobility. As a shared course of the DSC Shared University, it is also offered by the Autonomous Driving Systems major under `DSC-211013`.
- **Intended For:** Fourth-year students
- **Prerequisites:** Programming (Python, C, C++)
- **Credits:** 3 (3 hours per week)
- **Class Times:** Friday period 11
- **Classroom:** Accelerator ICT Convergence Building, Room 324
- **Class Format:** Non-face-to-face classes (theory lectures and presentations) and face-to-face classes (experiments and lab exercises) are combined, and the dates and times of the face-to-face classes are arranged with the students at the start of the course. The class methods are allocated as 80% lectures, 10% experiments and lab exercises, and 10% presentations. The lab environment is Ubuntu 18.04 (installed from a USB drive or in a VirtualBox virtual machine), ROS Melodic, Visual Studio Code, Qt 5.12.12, and Autoware.ai 1.14.0.

---

<br>

## 3. Assessment

| Item | Weight |
|:-----|-----:|
| Assignments | 20% |
| Midterm Exam | 30% |
| Final Exam | 30% |
| Attendance and Participation | 20% |

- **Grading:** Assessment scores are disclosed.
- **Assignments:** The assignments cover robot navigation system lab work and autonomous driving system design proposals and are announced in class.
- **Midterm Exam:** Replaced by a report in which students submit a video explaining the implementation of ROS nodes together with the implemented work.
- **Final Exam:** Held in week 15 as an online exam on the shared university LMS, with 14 multiple-choice and 11 written-answer questions.
- **Final Exam Scope:** from the `9주차_1 Autoware Quick Start` deck through the `14주차_3 Autoware ROS Node` deck, that is, Weeks 9-14.

---

<br>

## 4. Course Policies

- **Attendance:** Attendance is checked.

---

<br>

## 5. Weekly Plan and Progress

| Week | Class Dates (Fri) | Planned Topic | Lecture Decks Covered |
|:-----|:-----|:-----|:-----|
| W01 | 3/7 | Recent Trends in and Introduction to Mobile Robots | 01-01차시 이동 로봇 최근 동향 및 소개<br>01-02차시 ROS 개념 및 소개<br>01-03차시 ROS 개발 환경 및 방법 |
| W02 | 3/14 | Introduction to Autonomous Driving Software Development | 02-1차시 Autoware 구성 소개<br>02-2차시 ROS Autoware Node 개발<br>02-3차시 Autoware 구성 기술 요소별 소개 |
| W03 | 3/21 | Localization and Path Planning | 3주차_1_2차시<br>3주차_3차시 |
| W04 | 3/28 | Installing Linux and ROS | 4주차_1<br>4주차_2<br>4주차_3 |
| W05 | 4/4 | Installing and Testing Autoware | 5주차_1<br>5주차_2 ROS Autoware Node 개발 및 실습<br>5주차_3 ROS Autoware Node 개발 및 실습 |
| W06 | 4/11 | Message Passing Between ROS Nodes | 6주차_1 ROS Autoware Node 노드 간 메시지 송/수신 1<br>6주차_2 ROS Autoware Node 노드 간 메시지 송/수신 2<br>6주차_3 ROS Autoware Node 노드 간 메시지 송/수신 2 |
| W07 | 4/18 | Multithreading in ROS Nodes | 7주차_1 ROS Autoware Node 멀티쓰레드 활용 노드 간 메시지<br>7주차_2 ROS Autoware Node 멀티쓰레드 활용 노드 간 메시지<br>7주차_3 ROS Autoware Node 멀티쓰레드 활용 노드 간 메시지 |
| W08 | 4/25 | Midterm exam | Midterm replacement report (due 5/3) |
| W09 | 5/2 | Mapping and Localization | 9주차_1 Autoware Quick Start<br>9주차_2 Autoware Map building<br>9주차_3 Autoware Localization |
| W10 | 5/9 | Path Planning | 10주차_1 Autoware Path Planning<br>10주차_2 Autoware Path Planning<br>10주차_3 Autoware Path Planning |
| W11 | 5/16 | Lateral Controller 1 | 11주차_1 자율주행차 횡방향 제어기<br>11주차_2 자율주행차 횡방향 제어기<br>11주차_3 자율주행차 횡방향 제어기 |
| W12 | 5/23 | Lateral Controller 2 | 12주차_1 자율주행차 횡방향 제어기<br>12주차_2 자율주행차 횡방향 제어기<br>12주차_3 Autoware 활용 Simulation |
| W13 | 5/30 | Autonomous Driving Sensors | 13주차_1 자율주행을 위한 Sensors<br>13주차_2 Control Area Network (CAN) BUS<br>13주차_3 Control Area Network (CAN) BUS |
| W14 | 6/6 | ROS CAN Communication Nodes and Implementation | 14주차_1 Autoware CAN Node<br>14주차_2 Autoware ROS Node<br>14주차_3 Autoware ROS Node |
| W15 | 6/13 | Final exam | Final exam |

`Ch15` and `Ch16` are supplementary units on topics that the classes did not cover (probabilistic state estimation, ROS 2 and the current Autoware), so they do not correspond to any week in the schedule above.

---

<br>

## 6. References

| Type | Contents |
|:-----|:-----|
| Lecture Materials | Slides (class handouts) and lab materials (a ROS Melodic installation script, the Moriyama sample data for the Autoware demo, and ROS node example code) provided by the instructor |
| Reference Book | R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed. New York, NY, USA: Springer, 2012. |
| Reference Literature | L. C. Chen, S. H. Huang, and B. H. Huang, "Precise 6DOF Localization of Robot End Effectors Using 3D Vision and Registration without Referencing Targets," in *Vision Sensors - Recent Advances*, F. J. Gallegos-Funes, Ed. London, U.K.: IntechOpen, 2022, doi: 10.5772/intechopen.107968. |
| Online Resources | Autoware(<https://www.autoware.org>), TIER IV MapTools(<https://tools.tier4.jp>), ROS Wiki(<https://wiki.ros.org>), Point Cloud Library(<https://pointclouds.org>), PathFinding.js(<https://qiao.github.io/PathFinding.js/visual/>), Kvaser(<https://www.kvaser.com>) |
| Supplementary-Unit References | Chapter 15: G. Welch and G. Bishop, "An introduction to the Kalman filter," Univ. North Carolina at Chapel Hill, Tech. Rep. TR 95-041, 2004; F. Dellaert, D. Fox, W. Burgard, and S. Thrun, "Monte Carlo localization for mobile robots," in *Proc. IEEE ICRA*, vol. 2, 1999, pp. 1322-1328; G. Grisetti, R. Kümmerle, C. Stachniss, and W. Burgard, "A tutorial on graph-based SLAM," *IEEE Intell. Transp. Syst. Mag.*, 2010; the localization lab of MIT Robotics: Science and Systems (<https://github.com/mit-rss/localization>). Chapter 16: ROS 2 Documentation (<https://docs.ros.org/en/jazzy/>), ROS 2 Design (<https://design.ros2.org>), Autoware Documentation (<https://docs.autoware.org>). Curriculum references: Stanford AA 274A (<https://stanfordasl.github.io/PoRA-I/aa274a_aut2627>), CMU 16-362 (<https://mral-cmu.github.io/schedule>). Supplement boxes: ROS 2 Documentation (Weeks 1 and 4), The RRT Page (<https://lavalle.pl/rrt/>, Week 10), Autoware Universe Documentation (<https://autowarefoundation.github.io/autoware_universe/>, Week 12), CiA CAN Knowledge (<https://www.can-cia.org/can-knowledge/>, Week 13) |

# Chapter 16 — Migrating to ROS 2

[Repository Guide](../../README.md) | [English](Concepts_Lecture.md) | [한국어](Concepts_Lecture.ko.md)

> **Last Updated:** 2026-12-20

> **Learning Objectives:**
> 1. Explain why software should move to ROS 2 from the end of ROS 1 support and the design goals of ROS 2, and choose a distribution by support period and Ubuntu version
> 2. Explain how nodes connect without a master through DDS discovery and `ROS_DOMAIN_ID`, comparing it with the master-based scheme of ROS 1
> 3. Decide whether a publisher and a subscriber connect, using the meaning of the QoS policies and the request-versus-offered compatibility rule
> 4. Port a catkin package and roscpp nodes to colcon, ament_cmake, and rclcpp, and arrange callbacks with different periods with executors and callback groups
> 5. Use parameters, launch files, and the `ros2` command-line tools, pairing each with its ROS 1 counterpart
> 6. Explain the components of current Autoware by matching them with the nodes of Autoware.ai

---

## Table of Contents

- [1. Why ROS 2 Is Needed](#1-why-ros-2-is-needed)
  - [1.1 End of ROS 1 Support](#11-end-of-ros-1-support)
  - [1.2 Design Goals of ROS 2](#12-design-goals-of-ros-2)
  - [1.3 What Changes and What Stays](#13-what-changes-and-what-stays)
- [2. Distributions and Support Periods](#2-distributions-and-support-periods)
  - [2.1 Support Policy of Distributions](#21-support-policy-of-distributions)
  - [2.2 Choosing a Distribution](#22-choosing-a-distribution)
- [3. Communication Without a Master](#3-communication-without-a-master)
  - [3.1 DDS and the RMW Layer](#31-dds-and-the-rmw-layer)
  - [3.2 Discovery: Finding Each Other Without a Master](#32-discovery-finding-each-other-without-a-master)
  - [3.3 ROS_DOMAIN_ID and Ports](#33-ros_domain_id-and-ports)
  - [3.4 The ROS 2 Daemon](#34-the-ros-2-daemon)
- [4. QoS: Setting the Quality of Communication](#4-qos-setting-the-quality-of-communication)
  - [4.1 QoS Policies](#41-qos-policies)
  - [4.2 Default Profiles](#42-default-profiles)
  - [4.3 The Request-Versus-Offered Compatibility Rule](#43-the-request-versus-offered-compatibility-rule)
  - [4.4 Example: Finding a Topic That Does Not Connect](#44-example-finding-a-topic-that-does-not-connect)
- [5. Workspaces and Builds](#5-workspaces-and-builds)
  - [5.1 colcon and ament](#51-colcon-and-ament)
  - [5.2 Underlays and Overlays](#52-underlays-and-overlays)
  - [5.3 package.xml and CMakeLists.txt](#53-packagexml-and-cmakeliststxt)
  - [5.4 Correspondence with catkin Commands](#54-correspondence-with-catkin-commands)
- [6. Nodes Rewritten in rclcpp](#6-nodes-rewritten-in-rclcpp)
  - [6.1 The Publisher hello_dsc](#61-the-publisher-hello_dsc)
  - [6.2 Line-by-Line Analysis of hello_dsc](#62-line-by-line-analysis-of-hello_dsc)
  - [6.3 The Subscriber controller](#63-the-subscriber-controller)
  - [6.4 Correspondence Between roscpp and rclcpp](#64-correspondence-between-roscpp-and-rclcpp)
  - [6.5 Building and Running](#65-building-and-running)
- [7. Executors and Callback Groups](#7-executors-and-callback-groups)
  - [7.1 Executors](#71-executors)
  - [7.2 Callback Groups](#72-callback-groups)
  - [7.3 Example: Two Timers with Different Periods](#73-example-two-timers-with-different-periods)
- [8. Parameters and Launch](#8-parameters-and-launch)
  - [8.1 Parameters Declared per Node](#81-parameters-declared-per-node)
  - [8.2 Launch Files](#82-launch-files)
- [9. Command-Line and Visualization Tools](#9-command-line-and-visualization-tools)
  - [9.1 The ros2 Command](#91-the-ros2-command)
  - [9.2 rosbag2](#92-rosbag2)
  - [9.3 tf2, RViz2, and rqt](#93-tf2-rviz2-and-rqt)
- [10. Autoware Today](#10-autoware-today)
  - [10.1 Autoware Core and Universe](#101-autoware-core-and-universe)
  - [10.2 Versions and Installation Environment](#102-versions-and-installation-environment)
  - [10.3 Components and Their Autoware.ai Counterparts](#103-components-and-their-autowareai-counterparts)
  - [10.4 The Planning Simulator](#104-the-planning-simulator)
- [Concept Applications](#concept-applications)
- [Summary](#summary)
- [Self-Check Questions](#self-check-questions)
- [References](#references)

---

<br>

## 1. Why ROS 2 Is Needed

### 1.1 End of ROS 1 Support

As Week 1, Section 2.6 showed, support for Noetic, the last ROS 1 distribution, ended on May 31, 2025, and Melodic and Ubuntu 18.04, which this course used (Week 4, Section 3), reached their end of support even earlier. A distribution whose support has ended receives no further security patches or bug fixes, and no binary packages are built for new Ubuntu versions. New robot software is therefore built on ROS 2. Autoware took the same path: Autoware.ai, based on ROS 1, ended its support at the end of 2022, and development moved to Autoware Core and Universe, based on ROS 2 (Week 2, Section 1, and Section 10 of this chapter).

This chapter ports the nodes built in Weeks 5-7 and the tools used in Weeks 4 and 6 to ROS 2 one at a time and summarizes what changes. Since the concepts of nodes, topics, and messages stay the same, only the changed parts need to be added on top of what the earlier units taught.

### 1.2 Design Goals of ROS 2

ROS 1 was built on the assumption of a single research robot carrying a high-performance computer, used on a network with good connectivity and without real-time requirements [1]. As robots spread into more fields, the following situations, for which ROS 1 is a poor fit, became important [1].

- **Teams of multiple robots:** Several robots work together as one system.
- **Small embedded platforms:** Computers with few resources, such as microcontrollers, also take part in a ROS system.
- **Real-time systems:** Real-time control is supported even across communication between processes and between computers.
- **Non-ideal networks:** The system behaves as well as it can on lossy or poor-quality networks such as wireless links.
- **Production environments:** The software must be usable in real products, beyond laboratory demonstrations.
- **Prescribed patterns:** The ways of building and structuring large systems are prescribed so that each developer does not build them differently.

To meet these goals, ROS 2 does not build its own communication layer but uses DDS, an industry standard (Section 3). Because API changes incompatible with ROS 1 were needed, ROS 2 was built anew as a separate project instead of modifying ROS 1, and ROS 1 was kept stable in the meantime [1].

> **Note:** **Communication security.** ROS 2 uses the plugins of the DDS security specification to provide encryption of communication between nodes, authentication of the participants that send data, integrity checks, and domain-wide access control [2]. The unit that holds one security policy is called a **security enclave**, and an enclave consists of six files, including a certificate and a private key that give its identity and a document that defines its permissions [2]. These files are created with the `ros2 security` command.

### 1.3 What Changes and What Stays

The concepts of nodes, topics, messages, services, parameters, and packages (Week 1, Section 2.2) stay the same in ROS 2. What changes is how these concepts are implemented and the tools around them.

| Area | ROS 1 (this course) | ROS 2 | This chapter |
|:-----|:-----|:-----|:-----|
| How nodes find each other | Register with and query the master (`roscore`) | Distributed DDS discovery, no master | Section 3 |
| Communication protocol | XMLRPC, TCPROS | DDS (RTPS, UDP) | Section 3 |
| Communication quality settings | Queue size, latching | QoS policies | Section 4 |
| Build | catkin (`catkin_make`) | colcon and ament | Section 5 |
| C++ API | roscpp | rclcpp | Section 6 |
| Callback processing | `ros::spin`, multithreaded spinners | Executors and callback groups | Section 7 |
| Parameters | Parameter server inside the master | Declared per node | Section 8 |
| Launch files | XML | Python, XML, YAML | Section 8 |
| Command-line tools | Several commands such as `rosnode` and `rostopic` | Subcommands of a single `ros2` command | Section 9 |
| Autoware | Autoware.ai | Autoware Core and Universe | Section 10 |

*Table 1. Areas that change between ROS 1 and ROS 2*

---

<br>

## 2. Distributions and Support Periods

### 2.1 Support Policy of Distributions

A new ROS 2 distribution comes out every year around May 23 (World Turtle Day) [3]. According to REP 2000, a distribution released in an even year is a **long-term support (LTS)** distribution and is supported for about five years (four years and eleven months after its release), matching the standard support period of the Ubuntu LTS released a month earlier. A distribution released in an odd year targets the same Ubuntu as the preceding LTS distribution, is supported for only 1.5 years, and overlaps with the next LTS distribution by six months to give time for the transition [4]. A distribution gives full Tier 1 support to only one Ubuntu LTS version [4]. Pairing even-year distributions with an Ubuntu LTS and supporting them for five years is the same idea as the ROS 1 LTS rule (Week 1, Section 2.6).

| Distribution | Kind | Release | End of support | Tier 1 Ubuntu |
|:-----|:-----|:-----|:-----|:-----|
| Lyrical Luth | LTS | 2026-05-22 | May 2031 | 26.04 Resolute |
| Kilted Kaiju | Non-LTS | 2025-05-23 | 2026-11-30 (ended) | 24.04 Noble |
| Jazzy Jalisco | LTS | 2024-05-23 | May 2029 | 24.04 Noble |
| Iron Irwini | Non-LTS | 2023-05-23 | 2024-12-04 (ended) | 22.04 Jammy |
| Humble Hawksbill | LTS | 2022-05-23 | May 2027 | 22.04 Jammy |
| Rolling Ridley | Development | Updated continuously since June 2020 | Not applicable | Not applicable |

*Table 2. Recent ROS 2 distributions and their support periods (as of December 2026)*

The dates in Table 2 follow the list of distributions in the ROS 2 documentation [3], and the Ubuntu versions follow REP 2000 [4] and the supported-platforms page of Lyrical [5]. Lyrical is the twelfth ROS 2 distribution and is supported until May 2031 [6]. The next distribution, Makoa Mata-mata, is planned for May 2027 with support until December 2028 [3].

> **Definition:** The **Rolling distribution** is the development distribution that serves as the staging area for the next stable distribution and as the collection of the most recent development releases. As the name implies, it is updated continuously and can receive breaking changes in place [3].

### 2.2 Choosing a Distribution

A ROS 2 distribution is chosen in the following order.

1. **Match with the Ubuntu version:** Binary packages are built for the Tier 1 platforms, so choose the distribution that matches the Ubuntu LTS to be used. Ubuntu 22.04 means Humble, 24.04 means Jazzy, and 26.04 means Lyrical.
2. **Remaining support period:** A new project chooses the latest LTS with the most support left. The ROS 2 documentation also recommends the most recent stable distribution over Rolling for most users [3]. As of December 2026, Kilted has already reached its end of support, and Humble ends in May 2027.
3. **Requirements of the software to be used:** Just as Autoware.ai required Melodic and thereby fixed the distribution in Week 1, Section 2.6, large software packages support specific distributions. The Autoware installation documentation states that Autoware 2.0.0 officially supports Humble on Ubuntu 22.04 and Jazzy on Ubuntu 24.04 [7], and the following release, 2.1.0, also builds its Docker images for Humble and Jazzy [8]. The latest release as of December 2026 is the patch release 2.1.1 [9].
4. **Not mixing distributions:** Communication between nodes built against different distributions is not guaranteed. It may work, but it is not supported and should not be relied upon. Even within one distribution, communication between nodes that use different DDS implementations is not guaranteed [3].

> **Key Point:** A system that uses Autoware and is newly built in December 2026 fits Ubuntu 24.04 with Jazzy (supported until May 2029), the longer-supported of the two combinations that Autoware 2.0.0 officially supports and for which 2.1.0 builds its images. Lyrical has the longest support period but is neither on the support list of 2.0.0 nor among the image targets of 2.1.0.

---

<br>

## 3. Communication Without a Master

### 3.1 DDS and the RMW Layer

ROS 1 used its own communication scheme of the master, XMLRPC, and TCPROS (Week 1, Section 3.2). ROS 2 hands discovery, serialization, and transport to DDS and its communication protocol RTPS [10].

> **Definition:** **DDS (Data Distribution Service)** is an industry-standard publish-subscribe middleware defined by the OMG (Object Management Group). Several vendors provide implementations, and it offers distributed discovery, in which participants find each other without a central server, and QoS settings that select the quality of transport [10].

> **Definition:** **RTPS (Real-Time Publish-Subscribe)** is the wire protocol that DDS implementations use to communicate over a network. It is also called DDSI-RTPS [10].

> **Definition:** **RMW (ROS middleware interface)** is the abstract middleware interface used by the upper layers of ROS 2. Each DDS implementation has an `rmw` package that implements this interface, so the DDS implementation can be changed without changing the code of the upper layers [10].

```mermaid
flowchart TB
    A["User code (nodes)"]
    B["Client libraries<br>rclcpp (C++), rclpy (Python)"]
    C["rcl (common functionality, in C)"]
    D["rmw interface"]
    E["DDS implementations<br>Fast DDS, Cyclone DDS, Connext DDS"]
    F["RTPS protocol, UDP"]
    A --> B --> C --> D --> E --> F
```

*Figure 1. Layered communication structure of ROS 2*

Read Figure 1 from the top. A node uses rclcpp in C++ or rclpy in Python. Both client libraries take their language-independent common functionality (such as namespace handling) from the C library `rcl`, so they behave the same whatever the language [11]. Below `rcl`, the `rmw` interface wraps the actual DDS implementation. The supported implementations are eProsima Fast DDS (`rmw_fastrtps_cpp`), Eclipse Cyclone DDS (`rmw_cyclonedds_cpp`), RTI Connext DDS (`rmw_connextdds`), and GurumNetworks GurumDDS (`rmw_gurumdds_cpp`), and the default is Fast DDS, which is distributed with the binary packages [10].

The implementation is selected with the environment variable `RMW_IMPLEMENTATION` [12].

```bash
# run the talker demo with Connext DDS instead of the default
RMW_IMPLEMENTATION=rmw_connextdds ros2 run demo_nodes_cpp talker
```

### 3.2 Discovery: Finding Each Other Without a Master

In ROS 1, a connection started only after nodes registered their information with the master and the master told the subscriber the address of the publisher (the eight steps of Week 1, Section 3.3). In ROS 2 the nodes share this work among themselves, and the process is called **discovery**. Discovery proceeds as follows [13].

1. When a node starts, it advertises its presence to the other nodes on the network in the same ROS domain (set with the environment variable `ROS_DOMAIN_ID`).
2. The nodes that receive the advertisement respond with information about themselves so that the needed connections can be made and the nodes can communicate.
3. Nodes periodically advertise their presence again, so connections can be made with newly found nodes even after the initial discovery.
4. Nodes advertise to the other nodes when they go offline.

Nodes establish connections only with nodes whose QoS settings are compatible [13]. QoS is covered in Section 4.

```mermaid
sequenceDiagram
    participant T as talker (domain 0)
    participant L as listener (domain 0)
    Note over T,L: Same network, same ROS_DOMAIN_ID
    T->>L: 1. Start advertisement
    L->>T: 2. Response: own information (subscribed topic, type, QoS)
    Note over T,L: Connect if topic name and type match and QoS is compatible
    T->>L: Data transfer (RTPS)
    T-->>L: 3. Periodic re-advertisement
    T-->>L: 4. Offline advertisement
```

*Figure 2. Discovery process in which two nodes find each other without a master*

| Item | ROS 1 (Week 1, Section 3.3) | ROS 2 |
|:-----|:-----|:-----|
| Where connection information is kept | In the single master | In each node (distributed) |
| What must be started first | `roscore` | Nothing |
| How nodes find each other | Register with the master (`registerPublisher`, `registerSubscriber`) and receive its notification (`publisherUpdate`) | Nodes in the same domain advertise and respond to each other |
| Connection condition | Same topic name and message type | Same topic name and type, and compatible QoS |
| Data transfer | Directly between nodes over TCPROS | Directly between nodes over DDS (RTPS) |
| When the central node stops | No new connections can be made if the master stops | There is no center to stop |

*Table 3. Comparison of the ROS 1 master scheme and ROS 2 distributed discovery*

In both schemes, the data after a connection is made goes directly between the nodes. The difference lies in the steps before the connection. In ROS 1 a node started without `roscore` stops and waits for the master, but in ROS 2 there is nothing to wait for, so nodes may be started in any order.

### 3.3 ROS_DOMAIN_ID and Ports

In Week 4, Section 5, several PCs were joined into one ROS system by setting `ROS_MASTER_URI` on every PC to the address of the same master and writing each PC's own address in `ROS_HOSTNAME`. In ROS 2, nodes on the same network that use the same domain ID connect automatically through the discovery of Section 3.2. The task is therefore reversed. Instead of settings that join systems, systems that share a network but must not mix (for example, two robot teams in the same laboratory) are separated by giving them different domain IDs.

> **Definition:** **ROS_DOMAIN_ID** is the environment variable that sets the domain to which a ROS 2 node belongs. Only nodes with the same domain ID find and communicate with each other, and domain 0 is used if it is not set [14].

| Item | ROS 1: `ROS_MASTER_URI`, `ROS_HOSTNAME` | ROS 2: `ROS_DOMAIN_ID` |
|:-----|:-----|:-----|
| Value | Address of the master (`http://<IP>:11311`), own address | Integer (safe values on Linux are 0-101) |
| What it does | Finds the master and announces the address other nodes connect to | Determines the UDP ports used for discovery and communication |
| Joining several PCs | Every PC points to the same master | Every PC uses the same domain ID (no setting needed with the default) |
| Separating systems | Start a separate master | Give a different domain ID |

*Table 4. Comparison of the ROS 1 network settings and ROS_DOMAIN_ID*

```bash
# put both terminals (or PCs) in domain 7
export ROS_DOMAIN_ID=7
ros2 run demo_nodes_cpp talker
```

DDS uses the domain ID to compute the UDP port numbers for discovery and communication [14]. A UDP port number is an unsigned 16-bit integer and cannot exceed 65535, and it must not overlap the ephemeral port range that the operating system hands out temporarily, so that it does not collide with other network services. The default ephemeral port range on Linux is 32768-60999, so the safe domain IDs are 0-101 and 215-232 [14].

The rule can be read from the port examples in the documentation [14]. Domain 1 uses ports 7650 and 7651 for multicast, and domain 2 uses 7900 and 7901. The ports grow by 250 per domain, so the multicast ports of domain $d$ are $7400 + 250d$ and the next number. On one computer, each ROS 2 process becomes one DDS **participant**, and each participant uses two unicast ports. The first process (participant 0) in domain 1 uses 7660 and 7661, and the 120th process (participant 119) uses 7898 and 7899. Hence participant $p$ in domain $d$ uses $7410 + 250d + 2p$ and the next number.

| Domain $d$ | Multicast ports | Unicast ports of participant 0 | Unicast ports of participant 119 |
|:-----|:-----|:-----|:-----|
| 0 | 7400, 7401 | 7410, 7411 | 7648, 7649 |
| 1 | 7650, 7651 | 7660, 7661 | 7898, 7899 |
| 2 | 7900, 7901 | 7910, 7911 | 8148, 8149 |

*Table 5. UDP ports by domain ID and participant number*

The domain 1 row of Table 5 holds the values in the documentation, and the other rows are computed by the same rule. The 121st process in domain 1 (participant 120) would use $7410 + 250 + 240 = 7900$, which overlaps the multicast port of domain 2. Running more than 120 ROS 2 processes on one computer can therefore spill over into the ports of another domain or into the ephemeral port range [14].

> **[Computer Networks]** UDP is a transport-layer protocol that sends datagrams without setting up a connection, and the port number identifies the receiving process within a computer. Multicast sends one datagram to all receivers that have joined a group address at once. As Table 5 shows, DDS uses multicast ports per domain, so on a network that blocks multicast, discovery with the default settings may fail. Whether multicast works is tested with the `ros2 multicast` command.

### 3.4 The ROS 2 Daemon

Without a master, a command such as `ros2 node list` would have to wait for discovery every time and would be slow. ROS 2 therefore keeps a background process, the **ROS 2 daemon**, that continuously collects information about the ROS graph [15]. The daemon starts automatically the first time a query command such as `ros2 node list` or `ros2 topic list` is used. It communicates over localhost (127.0.0.1) and uses `ROS_DOMAIN_ID` as an offset for its port number, so a different domain ID runs a separate daemon. To stop a particular daemon with `ros2 daemon stop`, the command must be run with the same domain ID as that daemon [15].

> **Caution:** The daemon is not a master. Nodes connect through discovery even without the daemon, and the daemon only speeds up the queries of the command-line tools. If the command-line tools keep showing a node that has already exited, stop the daemon with `ros2 daemon stop` and query again.

---

<br>

## 4. QoS: Setting the Quality of Communication

### 4.1 QoS Policies

A ROS 1 topic sends messages mostly over the TCP-based TCPROS, and the developer could set little more than the queue size and whether the topic is latched (Week 6, Sections 3.3 and 3.6). ROS 2 selects the transport per publisher and per subscriber with the **QoS (Quality of Service)** policies of DDS. Within one system, each topic can be set differently, for example best-effort transport on a lossy wireless network and reliable transport for commands that must not be lost [16].

> **Definition:** A **QoS profile** is the bundle of QoS policy values applied to one publisher, subscriber, service server, or client [16].

| Policy | Value | Meaning | Similar feature in ROS 1 |
|:-----|:-----|:-----|:-----|
| History | keep last | Store only the most recent N messages | Queue size |
| | keep all | Store all messages, subject to the resource limits of the underlying middleware | |
| Depth | Integer N | Number of messages stored under keep last | Value of the queue size |
| Reliability | best effort | Attempt to deliver messages, but may lose them if the network is not robust | UDPROS |
| | reliable | Guarantee delivery, retrying several times if needed | TCPROS |
| Durability | transient local | The publisher becomes responsible for keeping messages and also sends them to late-joining subscribers | Latching |
| | volatile | Messages are not kept | Default behavior |
| Deadline | Duration | Maximum interval between successive messages published to a topic | None |
| Lifespan | Duration | Maximum time from publication to reception for which a message is not considered stale. Expired messages are silently dropped | None |
| Liveliness | automatic | When any publisher of a node publishes, all publishers of that node are considered alive for another lease duration | None |
| | manual by topic | The publisher is considered alive for another lease duration only if it asserts this through the API | None |
| Lease duration | Duration | If the publisher does not indicate that it is alive within this time, it is considered to have lost liveliness | None |

*Table 6. QoS policies and similar features in ROS 1*

The right column of Table 6 pairs features with similar roles. History and depth together are similar to the queue size of ROS 1, reliable transport is similar to TCPROS, best-effort transport to UDPROS, and transient local to latching [16]. DDS reliable transport, however, works through retransmission over UDP, not over TCP [16].

> **Definition:** **Best effort** is the reliability policy that sends a message once and does not resend it if it is lost. It suits data such as sensor data, where the latest value matters and past values soon become useless [16].

> **Definition:** **Transient local** is the durability policy in which the publisher becomes responsible for keeping the messages it has sent and also delivers them to subscribers that connect later [16].

### 4.2 Default Profiles

ROS 2 provides frequently used combinations as predefined profiles [16].

- **Default profile (publishers and subscribers):** keep last, depth 10, reliable, volatile. Giving only the integer 10 to `create_publisher`, as in the code of Section 6, means using this profile with depth 10.
- **Sensor data profile:** Uses best-effort transport and a smaller queue. For sensor data, receiving messages in time matters more than receiving every message. In rclcpp it is written `rclcpp::SensorDataQoS()` [17].

### 4.3 The Request-Versus-Offered Compatibility Rule

In ROS 1, a publisher and a subscriber with the same topic name and message type always connected. In ROS 2, the QoS must also match [16]. The decision follows the **request-versus-offered** model. The publisher offers the quality it can provide, and the subscriber requests the minimum quality it must receive. A connection is made only when the offer is equal to or stricter than the request [16].

| Publisher (offered) | Subscriber (requested) | Connection |
|:-----|:-----|:-----|
| best effort | best effort | Yes |
| best effort | reliable | No |
| reliable | best effort | Yes |
| reliable | reliable | Yes |

*Table 7. Compatibility of the reliability policy*

| Publisher (offered) | Subscriber (requested) | Connection | Messages received |
|:-----|:-----|:-----|:-----|
| volatile | volatile | Yes | New messages |
| volatile | transient local | No | None |
| transient local | volatile | Yes | New messages |
| transient local | transient local | Yes | New messages and kept earlier messages |

*Table 8. Compatibility of the durability policy*

If any one of the policies is incompatible, no connection is made. Even when the reliability policies are compatible, an incompatible durability policy prevents the connection [16]. Tables 7 and 8 follow from the same rule. The stricter values are reliable and transient local, so if the subscriber requests one of them while the publisher offers the looser value (best effort or volatile), the request cannot be met.

When an incompatible pair occurs, an "offered incompatible QoS" event arises at the publisher and a "requested incompatible QoS" event at the subscriber. A node can register callbacks for these events and handle them [16].

### 4.4 Example: Finding a Topic That Does Not Connect

**Example 1. A LiDAR topic.** A LiDAR driver publishes the point cloud topic `/points` with the sensor data profile (best effort). A node subscribes to this topic with the default profile (reliable) by giving only the integer 10, like the controller of Section 6.

1. The topic name and type are the same, so in ROS 1 the two would connect.
2. For reliability, the publisher offers best effort and the subscriber requests reliable, which is the second row of Table 7, so they do not connect.
3. As a result, `/points` appears in `ros2 topic list`, but the subscriber's callback is never called.
4. `ros2 topic info /points --verbose` shows the publishers and subscribers of a topic together with their QoS [18], so the different reliability settings of the two sides can be seen.
5. Changing the subscriber's QoS to `rclcpp::SensorDataQoS()` makes both sides best effort, and they connect. Changing the publisher to reliable instead also connects them (the fourth row of Table 7), but retransmissions over a wireless link may increase the delay.

**Example 2. A map published only once.** A map server publishes the map only once when it starts, and a visualization tool started a few seconds later subscribes to it. As with latching in Week 6, Section 3.6, the late-joining subscriber must also receive the map.

1. If both the publisher and the subscriber are volatile, they connect, but the map was published before the subscriber connected, so it is not received (the first row of Table 8).
2. If only the publisher is changed to transient local, they connect, but the subscriber requested volatile and receives only new messages. The map is not published again, so it is still not received (the third row).
3. If both the publisher and the subscriber are transient local, the kept map is delivered to the late-joining subscriber as well (the fourth row).
4. If only the subscriber is transient local, no connection is made at all (the second row).

> **Caution:** A topic that does not connect because of a QoS mismatch can look as though messages simply never arrive, without any error message. If a topic is in the topic list but no messages arrive, first compare the QoS of both sides with `ros2 topic info --verbose`.

---

<br>

## 5. Workspaces and Builds

### 5.1 colcon and ament

The catkin workspace of Week 5, Section 3 was built with `catkin_make`. ROS 2 uses the build tool **colcon**. colcon is an iteration on catkin_make, catkin_make_isolated, catkin_tools, and ament_tools [19], and `colcon build` was already used to build Autoware.ai in Week 4, Section 6 and to build an Autoware node in Week 14, Section 2. There colcon built catkin packages, and in ROS 2 it builds ament packages.

> **Definition:** **ament** is the build system of ROS 2 packages. C++ packages use the **ament_cmake** build type, which adds ament convenience functions to CMake, and Python packages use the setuptools-based **ament_python** build type [19], [20].

A ROS 2 workspace consists of the following folders [19].

| Folder | Contents | catkin counterpart (Week 5, Table 2) |
|:-----|:-----|:-----|
| `src` | Source code of the packages | Source space `src` |
| `build` | Intermediate files created per package | Build space `build` |
| `install` | Installed results per package and the environment setup scripts | Install space `install` |
| `log` | Logs left by each run of colcon | None |

*Table 9. Folders of a colcon workspace*

There is no catkin devel space `devel`. Build results are always installed into `install`, and nodes run from there. To avoid reinstalling every time a Python script or launch file changes, `colcon build --symlink-install` makes symbolic links to the sources in the install space instead of copies [19]. If a build stalls on a computer with little memory, `--executor sequential` builds the packages one at a time [19].

A workspace is created and built in the following order [21].

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
# create (or clone) packages here, then:
cd ~/ros2_ws
rosdep install -i --from-path src --rosdistro jazzy -y
colcon build
```

`rosdep install` finds and installs the dependencies required by the `package.xml` of the packages in `src` (rosdep from Week 4, Section 3). There is no step that initializes the workspace with `catkin_init_workspace` as in ROS 1. As long as there is a `src` folder, the folder above it becomes the workspace.

### 5.2 Underlays and Overlays

In Week 5, Section 3.2, the structure in which `devel/setup.bash` lays a workspace over the existing ROS installation was called an **overlay**. ROS 2 uses the same structure and calls the environment underneath the **underlay** [21].

> **Definition:** The **underlay** is the existing environment sourced before building a workspace, usually the ROS 2 installation in `/opt/ros/jazzy`. The underlay must contain every package that the overlay packages depend on [21].

```mermaid
flowchart TB
    O["Overlay: ~/ros2_ws/install<br>own packages such as hello_ros"]
    U["Underlay: /opt/ros/jazzy<br>rclcpp, std_msgs, turtlesim, and others"]
    O -- "depends on" --> U
```

*Figure 3. An overlay workspace placed on an underlay*

- If the overlay has a package with the same name as one in the underlay, the overlay package takes precedence [21].
- Build in a terminal where the underlay is sourced, and source the overlay in a **new terminal**, not in the terminal used for building. Sourcing the overlay in the terminal where the build was done can create complex problems [21].
- `install/local_setup.bash` adds only the packages of that workspace to the environment, while `install/setup.bash` also adds the underlay in which the workspace was created. Sourcing the underlay's `setup.bash` and then the overlay's `local_setup.bash` is therefore the same as sourcing the overlay's `setup.bash` alone [21].

```bash
# in a new terminal
source /opt/ros/jazzy/setup.bash      # underlay
cd ~/ros2_ws
source install/local_setup.bash       # overlay only
```

### 5.3 package.xml and CMakeLists.txt

The `hello_ros` package of Week 5, Sections 3.3-3.5 is made into a ROS 2 package. The package is created with `ros2 pkg create` instead of `catkin_create_pkg` [20].

```bash
cd ~/ros2_ws/src
ros2 pkg create --build-type ament_cmake --license Apache-2.0 \
  hello_ros
```

`package.xml` uses format 3 of REP 149 (the catkin package of Week 5 used format 2). Format 2 is also supported in ROS 2 [19]. The parts that change are the build tool dependency and the `export` section [22].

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

- **`<buildtool_depend>ament_cmake</buildtool_depend>`:** ament_cmake is used as the build tool instead of the `catkin` of Week 5.
- **`<depend>`:** A dependency needed both at build time and at run time. The package depends on rclcpp instead of roscpp.
- **`<export><build_type>`:** Tells colcon which build type to use for this package. A catkin package did not have this item.

`CMakeLists.txt` is as follows. It follows the Rolling tutorial of the ROS 2 documentation [23] and the C++ package migration guide [22].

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

- **`cmake_minimum_required(VERSION 3.14.4)`:** ROS 2 relies on newer CMake than ROS 1, and the minimum version is the one REP 2000 sets for each distribution. 3.14.4 is the value for Humble [22].
- **Several `find_package` lines:** Instead of the single line `find_package(catkin REQUIRED COMPONENTS roscpp std_msgs)` of Week 5, `find_package` is called for each package [22].
- **`target_link_libraries(... rclcpp::rclcpp ${std_msgs_TARGETS})`:** The target is linked against CMake targets instead of variables such as `${catkin_LIBRARIES}`. Message packages use the `${package_TARGETS}` variable [22]. The Jazzy tutorial writes `ament_target_dependencies(hello_dsc rclcpp std_msgs)` instead [24], but this macro was deprecated in Kilted and emits a warning at build time [25].
- **`install(TARGETS ... DESTINATION lib/${PROJECT_NAME})`:** Installs the executables into the install space. Without this line, `ros2 run` cannot find the executables [23].
- **`ament_package()`:** Called at the end of the file instead of the `catkin_package()` of Week 5 [22].

### 5.4 Correspondence with catkin Commands

| Task | ROS 1 (catkin, Week 5, Section 3) | ROS 2 (colcon, ament) |
|:-----|:-----|:-----|
| Initialize the workspace | `catkin_init_workspace` | Not needed (just create `src`) |
| Create a package | `catkin_create_pkg hello_ros std_msgs roscpp` | `ros2 pkg create --build-type ament_cmake hello_ros` |
| Build everything | `catkin_make` | `colcon build` |
| Build one package | `catkin_make --pkg hello_ros` | `colcon build --packages-select hello_ros` |
| Source the environment | `source devel/setup.bash` | `source install/setup.bash` |
| Build tool dependency | `<buildtool_depend>catkin</buildtool_depend>` | `<buildtool_depend>ament_cmake</buildtool_depend>` |
| Find dependencies | `find_package(catkin REQUIRED COMPONENTS ...)` | `find_package(... REQUIRED)` per package |
| Linking | `${catkin_LIBRARIES}` | `rclcpp::rclcpp`, `${std_msgs_TARGETS}` |
| Package declaration | `catkin_package()` | `ament_package()` |
| Exclude a package from the build | `CATKIN_IGNORE` file | `COLCON_IGNORE` file |

*Table 10. Correspondence between catkin and colcon with ament*

---

<br>

## 6. Nodes Rewritten in rclcpp

### 6.1 The Publisher hello_dsc

The `hello_dsc` node of Week 5, Section 6.4 kept 10 Hz with `ros::Rate` and published `hello world N` on the topic `hello_dsc_test`. Written in rclcpp, the same node is as follows. It has the same structure as the publisher in the official ROS 2 tutorial [24].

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

The biggest difference is the structure. In the code of Week 5, a `while (ros::ok())` loop inside `main` repeated publishing and sleeping. This code has no loop. The constructor creates a publisher and a 0.1-second timer, and `rclcpp::spin` then calls the timer callback `on_timer` every 0.1 seconds to publish.

### 6.2 Line-by-Line Analysis of hello_dsc

- **`#include "rclcpp/rclcpp.hpp"`:** The rclcpp header, corresponding to the `ros/ros.h` of Week 5, Section 5.1.
- **`#include "std_msgs/msg/string.hpp"`:** A message header gains the `msg` folder after the package name, and the file name changes from `String.h` to the underscore-separated lower-case `string.hpp`. The C++ type name also changes from `std_msgs::String` to `std_msgs::msg::String` [22].
- **`using namespace std::chrono_literals;`:** Allows numbers with time units such as `100ms`.
- **`class HelloDsc : public rclcpp::Node`:** By convention, a ROS 2 node is written as a class derived from `rclcpp::Node`. The node object itself does what the `ros::NodeHandle` of Week 5 did (creating publishers and subscribers).
- **`: Node("hello_dsc"), count_(0)`:** Passes the node name to the constructor of the base class. The node name, given as the third argument of `ros::init` in Week 5, Section 5.3, has moved here.
- **`create_publisher<std_msgs::msg::String>("hello_dsc_test", 10)`:** Corresponds to the `advertise` of Week 5. The second argument is a QoS instead of the ROS 1 queue size. Given only an integer, it uses the default profile of Section 4.2 with that value as the depth. Giving 1000 as in Week 5 is also fine.
- **`create_wall_timer(100ms, ...)`:** Creates a timer that calls the callback every 0.1 seconds. It replaces the period keeping done by `ros::Rate loop_rate(10)` and `loop_rate.sleep()` in Week 5, Section 6.4. It is the same idea as the `ros::Timer` of Week 7, Section 5.2.
- **`[this]() { this->on_timer(); }`:** The lambda function that the timer calls. It captures `this` and calls the member function `on_timer`.
- **`msg.data = "hello world " + std::to_string(count_++);`:** Builds the string with `std::to_string` instead of the `std::stringstream` of Week 5. Either works.
- **`RCLCPP_INFO(this->get_logger(), "%s", ...)`:** Corresponds to the `ROS_INFO` of Week 5, Section 5.7. The difference is that it takes a logger object as its first argument, and the output carries the node name [24], [26].
- **`pub_->publish(msg);`:** The publisher is a smart pointer, so it is called with `->` instead of `.`.
- **`rclcpp::init(argc, argv);`:** Initializes rclcpp. The command-line arguments are used for the `--ros-args` processing of Section 8.1.
- **`rclcpp::spin(std::make_shared<HelloDsc>());`:** Creates the node and processes timer and subscription callbacks until it shuts down. It plays the role of the `ros::spin` of Week 6, Section 3.5, and, as Section 7.1 shows, a single-threaded executor runs inside it.
- **`rclcpp::shutdown();`:** Cleans up rclcpp when `spin` returns after `Ctrl + C`.

### 6.3 The Subscriber controller

The `controller` of Week 6, Section 3.2 subscribed to `hello_dsc_test` and printed the received string in the form `hello_dsc_check: [...]`. Written in rclcpp, it is as follows. It has the same structure as the subscriber in the official tutorial [24].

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

- **`create_subscription<std_msgs::msg::String>(...)`:** Corresponds to the `n.subscribe` of Week 6. In ROS 1 the message type was determined by the parameter type of the callback, so no template argument was written, but rclcpp states the message type as a template argument.
- **`10`:** The QoS that takes the place of the queue size 1000 of Week 6. As with the publisher, it is the default profile with depth 10. The publisher also uses the default profile, so by the rule of Section 4.3 the two nodes connect.
- **`[this](std_msgs::msg::String::UniquePtr msg) {...}`:** The callback called each time a message arrives. A separate function like the `SensorCallback` of Week 6 would also work, but writing a lambda as the tutorial does lets it use the node's logger directly. The message arrives as a pointer, so it is accessed with `msg->data` as in Week 6.
- **The member `sub_`:** Just as a subscription was canceled in Week 6 when the `ros::Subscriber` object disappeared, in rclcpp the pointer returned by `create_subscription` must be kept as a member for the subscription to stay alive.

### 6.4 Correspondence Between roscpp and rclcpp

| Task | roscpp (Weeks 5-7) | rclcpp |
|:-----|:-----|:-----|
| Header | `ros/ros.h` | `rclcpp/rclcpp.hpp` |
| Message header and type | `std_msgs/String.h`, `std_msgs::String` | `std_msgs/msg/string.hpp`, `std_msgs::msg::String` |
| Initialization | `ros::init(argc, argv, "name")` | `rclcpp::init(argc, argv)`, node name in `Node("name")` |
| Node | `ros::NodeHandle n` | Class derived from `rclcpp::Node` |
| Publisher | `n.advertise<T>("topic", 1000)` | `create_publisher<T>("topic", 10)` |
| Subscriber | `n.subscribe("topic", 1000, cb)` | `create_subscription<T>("topic", 10, cb)` |
| Loop condition | `while (ros::ok())` | Timer and `rclcpp::spin` (`rclcpp::ok()` when a loop is used) |
| Period | `ros::Rate`, `ros::Timer` | `create_wall_timer` (`rclcpp::Rate` also exists) |
| Logging | `ROS_INFO(...)` | `RCLCPP_INFO(get_logger(), ...)` |
| Callback processing | `ros::spin()`, `ros::spinOnce()` | `rclcpp::spin(node)`, executors |
| Exit | `return 0` | `return 0` after `rclcpp::shutdown()` |

*Table 11. Correspondence between the roscpp and rclcpp APIs*

As the loop condition and period rows of Table 11 suggest, the loop structure of the Week 5 code can also be ported as it is. The migration example in the ROS 2 documentation creates the node with `rclcpp::Node::make_shared("talker")` and, inside a `while (rclcpp::ok())` loop with `rclcpp::Rate loop_rate(10)`, processes the callbacks that have arrived so far with `rclcpp::spin_all(node, 0s)` [26]. `rclcpp::Rate` is basically a drop-in replacement for `ros::Rate` [22]. A newly written node, however, follows the official tutorial and uses a class and a timer as in Section 6.1, and the executors and callback groups of Section 7 also assume this structure.

### 6.5 Building and Running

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

Unlike Week 6, Section 3.6, `roscore` is not started first. The two nodes find each other through the discovery of Section 3.2. `ros2 run <package> <executable>` corresponds to `rosrun` [27]. The command-line tools of Week 6, Section 5.4 change in the same way.

```bash
ros2 node list
ros2 topic list -t
ros2 topic echo /hello_dsc_test
ros2 topic hz /hello_dsc_test
```

`ros2 topic list -t` shows the message type together with each topic name, and `ros2 topic hz` measures the publishing rate [18]. The timer period is 0.1 seconds, so the result should be about 10 Hz.

---

<br>

## 7. Executors and Callback Groups

### 7.1 Executors

In Week 6, Section 3.4, roscpp put the callbacks of arrived messages into a callback queue, and `ros::spin` took them out and ran them. In rclcpp, the executor does this work.

> **Definition:** An **executor** is the rclcpp object that uses one or more operating-system threads to run the callbacks of subscriptions, timers, service servers, and so on according to incoming messages and events [17].

The `rclcpp::spin(node)` of Section 6.1 is shorthand for the following code [17].

```cpp
rclcpp::executors::SingleThreadedExecutor executor;
executor.add_node(node);
executor.spin();
```

An important difference from ROS 1 is where messages wait. An incoming message is not stored in a queue in the client library but kept in the middleware (DDS) until a callback takes it for processing [17]. The value that corresponds to the subscriber queue size of ROS 1 is therefore the QoS depth of Section 4.

rclcpp provides three executors [17].

- **Single-threaded executor (`SingleThreadedExecutor`):** The one thread that called `spin` runs all callbacks in turn. It is the executor used by `rclcpp::spin`.
- **Multi-threaded executor (`MultiThreadedExecutor`):** Creates a configurable number of threads to process several messages and events in parallel.
- **Static single-threaded executor (`StaticSingleThreadedExecutor`):** A single-threaded executor that reduces the cost of rescanning the subscriptions, timers, and so on of a node. It is used only with nodes that create all their subscriptions and timers during initialization.

All three executors can serve several nodes with `add_node` [17]. If the processing time of the callbacks is shorter than the interval at which messages arrive, they are processed roughly in arrival order, but when processing falls behind, the order can differ from the arrival order. These executors do not suit real-time applications that require well-defined execution times and order [17].

### 7.2 Callback Groups

Callback groups decide which callbacks may run at the same time under a multi-threaded executor.

> **Definition:** A **callback group** is the unit that groups callbacks and decides whether they may run concurrently. Callbacks in a **mutually exclusive** group are not run in parallel with each other, and callbacks in a **reentrant** group may be run in parallel. Callbacks in different groups may be run in parallel [17], [28].

Subscriptions and timers created without a callback group all go into the **default callback group** of the node, and the default callback group is mutually exclusive [28]. So if no group is set, as in the nodes of Sections 6.1 and 6.3, the callbacks of a node run one at a time even with a multi-threaded executor. A callback group is created with `create_callback_group` and assigned to a subscription through the `callback_group` member of `rclcpp::SubscriptionOptions` and to a timer as the third argument of `create_wall_timer` [17], [28].

The criteria for choosing callback groups are as follows [28].

- Put a callback that must never run in parallel with itself into a mutually exclusive group.
- Put callbacks that must never run in parallel with each other into the same mutually exclusive group.
- Put callbacks that may run in parallel into different mutually exclusive groups, or into a reentrant group if they may also run in parallel with themselves.

> **[Operating Systems]** When two threads read and write the same variable at the same time, a data race occurs whose result depends on the execution order. A mutex is a lock that lets only one thread at a time enter a critical section, and in C++ it is used through `std::mutex` and `std::lock_guard` (Week 7, Section 3.6).

### 7.3 Example: Two Timers with Different Periods

The `thread_prac` of Week 7, Section 4 used two pthreads to publish `Lidar_test` (a string) and `safety_test` (an integer) at 1 Hz and `compute_test_1` (the integer 100) at 10 Hz, and Week 7, Section 5 compared ways of doing the same with `ros::Rate`, `ros::Timer`, and multithreaded spinners. In rclcpp, the two timers are put into different callback groups and run with a multi-threaded executor.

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
        TH1["Thread 1"]
        TH2["Thread 2"]
    end
    subgraph G1["group_1 (mutually exclusive)"]
        T1["timer_1: 1 s<br>Lidar_test, safety_test"]
    end
    subgraph G2["group_2 (mutually exclusive)"]
        T2["timer_2: 0.1 s<br>compute_test_1"]
    end
    EX --> G1
    EX --> G2
    T1 -- "thread_num_test (mutex)" --- T2
```

*Figure 4. Two timers in different callback groups and a multi-threaded executor*

Read the code side by side with the `thread_prac` of Week 7.

1. **Timers instead of threads:** The bodies of the `thread_1` and `thread_2` functions of Week 7 have become `publishLidarAndSafety` and `publishCompute`. The function names follow the names given in Week 7, Section 5.1 to the loop bodies wrapped into functions. Instead of `usleep(1000000)` and `usleep(100000)`, the timer periods `1s` and `100ms` set the periods. The code that creates and detaches threads directly (Week 7, Section 2) also disappears.
2. **Two groups:** The two timers are in different mutually exclusive groups, so the multi-threaded executor can run the two callbacks at the same time on different threads. Even if the 1 Hz callback takes long, the 10 Hz callback runs on time. This corresponds to the combination of `ros::Timer` and a multithreaded spinner in Week 7, Section 5.3.
3. **Shared data:** `count_` and `true_false_test_` are used only by timer 1 and need no protection. `thread_num_test_` is incremented by timer 1 and read by timer 2, and the two callbacks can run at the same time, so it is protected with a mutex as in Week 7, Section 3.6. `std::lock_guard` locks when it is created and unlocks automatically when it leaves the block.
4. **Putting both in one group:** If the two timers are created without a group, both go into the default callback group (mutually exclusive). Then the two callbacks never run at the same time even with a multi-threaded executor, so no mutex is needed, but if one callback takes long, the other waits. This is the same as the combination of `ros::Timer` and `ros::spin` in Week 7, Section 5.2.
5. **Keeping the group objects:** `group_1_` and `group_2_` are kept as members. A callback group must be stored throughout the execution of the node, for example as a class member, or otherwise the executor cannot trigger its callbacks [17].

| Method in Week 7 (Week 7, Table 5) | rclcpp counterpart | Protecting shared data |
|:-----|:-----|:-----|
| pthread and `usleep` | Two timers, different groups, multi-threaded executor | Needed |
| Single thread and `ros::Rate` | `rclcpp::Rate` and `while (rclcpp::ok())` | Not needed |
| `ros::Timer` and `ros::spin` | Two timers, default group, `rclcpp::spin` | Not needed |
| `ros::Timer` and a multithreaded spinner | Two timers, different groups, multi-threaded executor | Needed |

*Table 12. Methods of Week 7 for tasks with different periods and their rclcpp counterparts*

> **Caution:** Using a multi-threaded executor without dividing the callbacks into groups produces no parallel execution. Conversely, once groups are divided to allow parallel execution, always check whether the two callbacks share any data and protect it.

---

<br>

## 8. Parameters and Launch

### 8.1 Parameters Declared per Node

The ROS 1 parameters of Week 1, Sections 2.2 and 2.3 were a shared dictionary in the parameter server inside the master. ROS 2 has no master and therefore no parameter server. Parameters exist **per node** and only while the node is alive [29].

- **Declaration:** By default, a node must declare in advance the parameters it accepts. The declaration sets the name and the default value (and thereby the type) [29].
- **Types:** bool, int64, float64, string, byte array, bool array, int64 array, float64 array, and string array. Attempts to change the type of a parameter at run time fail by default [29].
- **Change notification:** Callbacks called before and after a parameter changes can be registered to reject invalid values or to react to changed values [29].
- **Access from outside:** A node automatically has parameter services such as `/<node name>/describe_parameters`, and the `ros2 param` command uses these services [29].

Adding a parameter that sets the prefix of the message to the `hello_dsc` of Section 6.1 gives the following. It follows the official tutorial [30].

```cpp
// in the constructor of HelloDsc (Section 6.1)
this->declare_parameter("prefix", "hello world");

// in on_timer()
std::string prefix =
  this->get_parameter("prefix").as_string();
msg.data = prefix + " " + std::to_string(count_++);
```

The initial value is given with `-p` after `--ros-args` when the node is run. While it runs, the `ros2 param` command lists the parameters and changes their values [30], [31].

```bash
ros2 run hello_ros hello_dsc --ros-args -p prefix:=hi
ros2 param list
ros2 param set /hello_dsc prefix bye
ros2 param describe /hello_dsc prefix
```

`--ros-args` is also used to remap the node name and namespace. The node name changed with `__name:=hello2` in Week 5, Section 5.2 is changed in ROS 2 with `-r __node:=hello2` [31].

| Task | ROS 1 | ROS 2 |
|:-----|:-----|:-----|
| Remap a topic name | `foo:=bar` | `--ros-args -r foo:=bar` |
| Parameter | `_foo:=bar` | `--ros-args -p foo:=bar` |
| Node name | `__name:=foo` | `--ros-args -r __node:=foo` |
| Namespace | `__ns:=foo` | `--ros-args -r __ns:=foo` |

*Table 13. Correspondence of command-line arguments*

ROS 2 has no equivalent of the ROS 1 arguments `__ip`, `__hostname`, and `__master` [31]. They are all settings related to the master.

### 8.2 Launch Files

A ROS 1 launch file was written only in XML. A ROS 2 launch file can be written in Python, XML, or YAML, and the three formats do the same job [32]. For the simple case of starting several nodes together, XML or YAML is enough, and Python is the most flexible when logic such as conditions and loops is needed [32]. The following Python launch file starts `hello_dsc` and `controller` together. It has the same structure as the examples in the official documentation [32], [33].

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

The same content written in XML is as follows [32].

```xml
<launch>
  <node pkg="hello_ros" exec="hello_dsc" name="hello_dsc">
    <param name="prefix" value="hello world"/>
  </node>
  <node pkg="hello_ros" exec="controller" name="controller"/>
</launch>
```

- **`generate_launch_description()`:** A Python launch file must define this function and return a `LaunchDescription`. The file name ends with `launch.py` so that `ros2 launch` recognizes it, and `_launch.py` is recommended [32].
- **`executable` / `exec`:** The name of the executable. It takes the place of the `type` attribute in ROS 1 XML.
- **`parameters=[{...}]` / `<param>`:** Gives the initial values of the parameters of Section 8.1.
- **No `roscore`:** The ROS 1 `roslaunch` started a master as well if none was running, but ROS 2 has no master to start.

To install launch files with the package, add the following before `ament_package()` in `CMakeLists.txt`, and add `<exec_depend>ros2launch</exec_depend>` to `package.xml` [33], [34].

```cmake
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/)
```

```bash
ros2 launch hello_ros hello_launch.py
```

---

<br>

## 9. Command-Line and Visualization Tools

### 9.1 The ros2 Command

The command-line tools of ROS 1 were separate commands such as `rosnode`, `rostopic`, and `rosmsg` (Week 4, Section 4, and Week 6, Section 5.4). ROS 2 gathers them into a single `ros2` command with subcommands [15].

| Task | ROS 1 | ROS 2 |
|:-----|:-----|:-----|
| Start the master | `roscore` | None |
| Run a node | `rosrun <package> <node>` | `ros2 run <package> <executable>` |
| Run a launch file | `roslaunch <package> <file>` | `ros2 launch <package> <file>` |
| Node list and information | `rosnode list`, `rosnode info` | `ros2 node list`, `ros2 node info` |
| Topic list, contents, rate | `rostopic list`, `echo`, `hz` | `ros2 topic list`, `echo`, `hz` |
| Publish to a topic | `rostopic pub` | `ros2 topic pub` |
| Show a message type | `rosmsg show` | `ros2 interface show` |
| Services | `rosservice list`, `call` | `ros2 service list`, `call` |
| Parameters | `rosparam list`, `get`, `set` | `ros2 param list`, `get`, `set` |
| Record and play back | `rosbag record`, `play`, `info` | `ros2 bag record`, `play`, `info` |
| Create a package | `catkin_create_pkg` | `ros2 pkg create` |
| Node graph | `rqt_graph` | `rqt_graph` |

*Table 14. Correspondence of ROS 1 and ROS 2 command-line tools*

The subcommands of `ros2` also include `action` for actions, `doctor` for checking the system, `multicast` for testing multicast, `daemon` for the daemon, and `security` for creating security files [15]. Another difference is that message, service, and action types are all shown with `ros2 interface`. For example, the type of the turtlesim velocity command is shown with `ros2 interface show geometry_msgs/msg/Twist` [18]. Type names also contain the `msg` folder.

### 9.2 rosbag2

The tool that records and plays back topics is `ros2 bag` [35].

```bash
ros2 bag record -o subset /turtle1/cmd_vel /turtle1/pose
ros2 bag info subset
ros2 bag play subset
```

`-o` is the name of the folder to record into. A ROS 1 bag was a single `.bag` file, but `ros2 bag` creates a folder and places `metadata.yaml` and the recorded data file in it [35]. Since Iron, the default format of the data file is **MCAP**. Before that it was an SQLite3 database, and SQLite3 can still be selected, and playback works with both formats [36]. MCAP was developed under the influence of the ROS 1 bag format, has many features missing from the SQLite3 format, and performs better [36]. `ros2 bag info` shows the storage format (`Storage id: mcap`), the duration, and the message count per topic [35].

### 9.3 tf2, RViz2, and rqt

- **tf2:** The transform library that keeps track of the relationships between multiple coordinate frames over time. It manages the relationships in a tree structure buffered in time and transforms points and vectors between any two coordinate frames at any desired time [37]. It is the same concept as tf2 in ROS 1 and is used for the coordinate transforms of Week 9, Section 2 and for Autoware frames such as `map` and `base_link` (Section 10.3).
- **RViz2:** The ROS 2 version of the ROS 1 RViz, started with `ros2 run rviz2 rviz2` [38].
- **rqt:** rqt tools such as `rqt_graph` also exist in ROS 2 and can also be started with `ros2 run rqt_graph rqt_graph` [18].

---

<br>

## 10. Autoware Today

### 10.1 Autoware Core and Universe

As Week 2, Section 1 showed, the Autoware Foundation announced in 2020 that support for Autoware.ai would end at the end of 2022, and the Autoware.ai repository has been archived [39]. Development moved to Autoware Core and Universe, based on ROS 2, from 2022 [39].

Current Autoware is explained by two ideas [40].

- **Microautonomy architecture:** Autonomous driving is assembled from many small modules with clear inputs and outputs instead of one monolithic block. For example, even if the default object detector is replaced with a neural network that is good at finding construction cones, the downstream tracking, planning, and control modules keep working, because they only receive "objects".
- **Core and Universe repository model:** Packages are divided into the two layers below.

> **Definition:** **Autoware Core** is the collection of foundational packages maintained by the Autoware Foundation. It goes through unit tests, a coverage gate, a stricter static analysis profile, and CI on every supported ROS distribution, and serves as a stable platform [40].

> **Definition:** **Autoware Universe** is the broader collection of open-source packages contributed by individuals, companies, and research groups. It serves as a sandbox for sharing new ideas and algorithms quickly [40].

Dependencies point inward. Universe depends on Core, but Core never depends on Universe. When a Universe package becomes mature and stable enough, it can be adopted into Core [40]. For example, Autoware 2.1.0 moved the CUDA base packages out of Universe into Core, in the new repository `autoware_cuda` [8]. Autoware.ai, seen in Week 2, Section 1, had strong coupling between modules and was hard to modify. The two ideas aim to reduce such coupling by making the module interfaces and the repository boundaries clear.

### 10.2 Versions and Installation Environment

Autoware releases come about every two to three months; 1.8.0 came out in May 2026, 1.9.0 in July, and 2.0.0 in October [41], followed by 2.1.0 on November 10, 2026 [8] and the patch release 2.1.1 on December 1, 2026 [9]. The Autoware version is numbered separately from the versions of its sub-repositories. For example, Autoware 2.0.0 uses `autoware_core` 1.10.0 [41], 2.1.0 keeps 1.10.0 [8], and 2.1.1 raises it to 1.10.1 [9].

Autoware 2.0.0 officially supports Ubuntu 22.04 with ROS 2 Humble and Ubuntu 24.04 with ROS 2 Jazzy [7], and the Docker images of 2.1.0 are built for the same Humble and Jazzy, for amd64 and arm64 [8]. It can be installed from prebuilt Docker images or built from source, and Autoware Core can also be installed as binary packages from the ROS build farm. Installing up to Universe gives the full Autoware stack, and installing only Core gives only the essential packages [7].

### 10.3 Components and Their Autoware.ai Counterparts

The rule-based stack of Autoware consists of seven components [42].

```mermaid
flowchart LR
    S["Sensing<br>sensor data"] --> P["Perception<br>objects, traffic lights"]
    S --> L["Localization<br>own pose, velocity"]
    M["Map<br>point cloud map, vector map"] --> L
    M --> PL["Planning<br>route, trajectory"]
    P --> PL
    L --> PL
    PL --> C["Control<br>steering, speed commands"]
    L --> C
    C --> V["Vehicle interface<br>vehicle-specific commands"]
    V -- "vehicle status" --> L
```

*Figure 5. Data flow among the seven components of Autoware*

The Autoware.ai nodes seen in Week 2, Section 3 and in Week 3 correspond to the components of current Autoware as follows. A node was not moved directly into one package; the table pairs each node with the current package that plays the same role.

| Role | Autoware.ai (this course) | Current Autoware | Source |
|:-----|:-----|:-----|:-----|
| Launching and settings | Runtime Manager (Week 4, Section 6, Week 9, Section 1) | Launch files of `autoware_launch`, RViz panels | [43], [44] |
| Map-matching localization | `ndt_matching` (Week 3, Section 3, Week 9, Section 4) | `autoware_ndt_scan_matcher` (Core) | [45] |
| Fusing pose and velocity | Used the result of `ndt_matching` as it is (Week 9, Section 4) | `autoware_ekf_localizer` (Core) | [45] |
| Route planning | `waypoint_loader`, `lane_rule`, `lane_select` (Week 2, Section 3) | Mission planning `autoware_mission_planner_universe`, behavior planning Behavior Path Planner | [46] |
| Velocity planning | `velocity_set` (Week 2, Section 3) | Behavior Velocity Planner, Motion Velocity Planner, Velocity Smoother | [46] |
| Path following | `pure_pursuit` (Week 3, Section 6, Week 12, Section 3) | `autoware_trajectory_follower_node`: lateral MPC (default) or pure pursuit, longitudinal PID | [47] |
| Command arbitration | `twist_filter`, `twist_gate` (Week 2, Section 3, Week 14, Section 1) | `autoware_vehicle_cmd_gate` | [47] |
| Connection to the vehicle | CAN node (Week 14, Section 3) | Vehicle interface: `autoware_raw_vehicle_cmd_converter` and a vehicle-specific interface | [48] |
| Simulator | `wf_simulator` (Week 12, Section 3) | `autoware_simple_planning_simulator` | [43] |

*Table 15. Autoware.ai nodes and the corresponding packages of current Autoware*

Read Table 15 component by component.

1. **Localization:** The default configuration uses NDT as the pose estimator and gyro odometry (`autoware_gyro_odometer`) as the twist estimator, and `autoware_ekf_localizer`, built on an extended Kalman filter (EKF), fuses the two [45]. The NDT matching of Week 3, Section 3 is still used, with an added step that fuses its result with velocity measurements. The principle of this fusion is covered in Chapter 15, Section 7. The fused pose and velocity come out on the topic `/localization/kinematic_state` (`nav_msgs/msg/Odometry`), and the EKF localizer publishes the tf from `map` to `base_link` [45].
2. **Planning:** Mission planning finds the route from the start to the destination on the Lanelet2 vector map as lane IDs, behavior planning applies traffic rules such as lane changes, entry into intersections, and stops at stop lines, and motion planning creates a trajectory with ride comfort in mind [46]. A major difference is that it receives a destination on the map instead of the waypoint file of Week 2, Section 3.
3. **Control:** The lateral controller of the trajectory follower is chosen between `mpc` (default) and `pure_pursuit` with the launch argument `lateral_controller_mode`, and the longitudinal controller is PID [47]. The lateral vehicle motion models and path-following principles of Weeks 11-12 underlie these controllers. The control command is an `autoware_control_msgs/msg/Control` message on the topic `/control/command/control_cmd`, carrying lateral values (target steering angle and steering rate) and longitudinal values (target velocity, acceleration, and jerk) [47].
4. **Vehicle interface:** The CAN node of Week 14 received `/vehicle_cmd` and converted it into the vehicle's CAN frames. In current Autoware, `autoware_raw_vehicle_cmd_converter` converts the target acceleration into accelerator and brake pedal values (with the accel map and the brake map) and the target steering into a steering command, and a vehicle-specific interface node (for example, `pacmod_interface`) communicates with the vehicle's drive-by-wire system [48]. Building, for each vehicle, the last node that handles the vehicle's own protocol is the same as in Week 14.

> **Note:** **Architecture 2.0.** Autoware 2.0.0 introduced Architecture 2.0, which adds learned planning next to rule-based planning. A generator makes candidate trajectories and a selector checks the candidates and picks one, and the rule-based planning stack becomes one of the generators. In 2.0.0 the rule-based stack is still the default [49].

### 10.4 The Planning Simulator

Week 12, Section 3 tested the path following of Autoware.ai without a vehicle by using `wf_simulator`. In current Autoware, **planning simulation** plays the same role. It does not simulate sensing, perception, or localization, and it tests the planning and control components [50]. After the sample map is downloaded, it is started with the following command [51].

```bash
source ~/autoware/install/setup.bash
ros2 launch autoware_launch planning_simulator.launch.xml \
  map_path:=$HOME/autoware_data/maps/sample-map-planning \
  vehicle_model:=sample_vehicle sensor_model:=sample_sensor_kit
```

`map_path` must use `$HOME` instead of `~`. With `~`, the map fails to load [51]. When RViz2 opens, lane driving is tested in the following order [44].

1. Press `2D Pose Estimate` in the toolbar (shortcut `P`) and drag on the map to set the initial position and heading of the vehicle. The heading must match the direction of the lane.
2. Set the goal position and heading with `2D Goal Pose` (shortcut `G`). If it is set correctly, the planned path from the initial pose to the goal appears.
3. Pressing the `Auto` button in the `AutowareStatePanel` starts the vehicle. The same can be done with a service call of the AD API. The AD API is the external interface through which systems outside Autoware, such as fleet management, use Autoware's capabilities [40].

```bash
ros2 service call /api/operation_mode/change_to_autonomous \
  autoware_adapi_v1_msgs/srv/ChangeOperationMode {}
```

For safety, the default maximum velocity is limited to 15 km/h, and it is changed with the `max_vel` parameter in the planning configuration file [51]. What was done with the buttons of the Runtime Manager in Week 9, Section 1 can be seen as split into launch arguments, RViz2 panels, and AD API services.

---

<br>

## Concept Applications

**True/False Check:**

| Statement | Judgment and Reason |
|:-----|:------------|
| In ROS 2, a program corresponding to `roscore` must still be started before running nodes. | **F.** ROS 2 has no master, and nodes find each other through discovery with the nodes of the same domain. |
| If the nodes of two PCs cannot see each other, first check whether the two PCs have the same `ROS_DOMAIN_ID`. | **T.** Only nodes with the same domain ID find each other. If it is not set, both are 0. |
| A reliable publisher and a best-effort subscriber do not connect. | **F.** The offer (reliable) is stricter than the request (best effort), so they connect. It is the opposite pair that does not connect. |
| `rclcpp::spin(node)` processes callbacks with a multi-threaded executor. | **F.** `rclcpp::spin` uses a single-threaded executor. |
| Even with a multi-threaded executor, the callbacks of a node with no callback groups set do not run at the same time. | **T.** Callbacks without a group all go into the default callback group, which is mutually exclusive. |
| After `colcon build` finishes, `devel/setup.bash` is sourced. | **F.** A colcon workspace has no `devel`, and `install/setup.bash` is sourced. |
| In ROS 2, parameters remain even after the node exits. | **F.** Parameters exist per node and only while the node is alive. |
| Autoware 2.1, the latest minor version as of December 2026, can be used with ROS 2 Jazzy. | **T.** 2.1.0 builds its Docker images for Jazzy and Humble, the two distributions that 2.0.0 officially supports on Ubuntu 24.04 and 22.04. |

---

<br>

## Summary

| Concept | Key Summary |
|:--------|:------------|
| Why move to ROS 2 | ROS 1 support ended in May 2025 with Noetic. ROS 2 was built anew on DDS with goals of multiple robots, embedded platforms, real time, unreliable networks, and production environments. |
| Distributions | Even-year LTS distributions are supported for about five years, odd-year distributions for 1.5 years. As of December 2026, Humble (22.04), Jazzy (24.04), and Lyrical (26.04) are supported. |
| DDS and RMW | Communication is done by a DDS implementation over RTPS, and the `rmw` interface wraps the implementation, which is switched with `RMW_IMPLEMENTATION`. The default is Fast DDS. |
| Discovery | Nodes advertise their start, periodic presence, and exit in the same domain and connect with nodes whose QoS is compatible. There is no master and no `roscore`. |
| ROS_DOMAIN_ID | Nodes with the same value communicate, and the default is 0. The multicast ports of domain $d$ start at $7400 + 250d$, and the safe values on Linux are 0-101. |
| QoS | Policies such as history, depth, reliability, and durability are set per publisher and subscriber. The default profile is keep last 10, reliable, volatile. |
| Compatibility rule | A connection requires the offer to be equal to or stricter than the request. A best-effort publisher with a reliable subscriber, and a volatile publisher with a transient-local subscriber, do not connect. |
| colcon and ament | Build with `colcon build` and source `install/setup.bash`. There is no `devel`, and `package.xml` format 3 and `ament_package()` are used. |
| rclcpp nodes | A class derived from `rclcpp::Node` uses `create_publisher`, `create_subscription`, and `create_wall_timer`, and `rclcpp::spin` processes the callbacks. |
| Executors and callback groups | Executors run callbacks, and a multi-threaded executor with different callback groups runs callbacks in parallel. The default callback group is mutually exclusive. |
| Parameters and launch | Parameters are declared per node and handled with `--ros-args -p` and `ros2 param`. Launch files are written in Python, XML, or YAML and run with `ros2 launch`. |
| Command-line tools | They are gathered into subcommands of a single `ros2` command, such as `ros2 node`, `ros2 topic`, `ros2 interface`, `ros2 param`, and `ros2 bag`. The default storage format of rosbag2 is MCAP. |
| Autoware today | It is divided into Core (a stable foundation) and Universe (broad contributions). 2.0.0 officially supports Humble and Jazzy, 2.1.0 builds its images for the same two, and the latest release is 2.1.1 (December 2026). Principles such as NDT matching and pure pursuit remain in use inside the Localization and Control components. |

---

<br>

## Self-Check Questions

1. **Choosing a distribution:** Autoware is to be used on a new PC with Ubuntu 24.04. Choose the ROS 2 distribution to install as of December 2026, and explain why Kilted and Lyrical are not chosen.

   <details>
   <summary>Answer</summary>

   Install Jazzy. Jazzy is an LTS distribution that supports Ubuntu 24.04 at Tier 1, is supported until May 2029, and is one of the two combinations (22.04 with Humble, 24.04 with Jazzy) that Autoware 2.0.0 officially supports and for which 2.1.0 builds its Docker images. Kilted also targets Ubuntu 24.04, but it is a non-LTS distribution whose support already ended on 2026-11-30. Lyrical has the longest support, until May 2031, but its Tier 1 platform is Ubuntu 26.04, and it is neither on the support list of Autoware 2.0.0 nor among the image targets of 2.1.0.

   </details>

2. **Master and discovery:** In a ROS 1 system, what happens if `roscore` is stopped while nodes are communicating and a new subscriber node is started? Also explain why the same situation does not arise in ROS 2.

   <details>
   <summary>Answer</summary>

   In ROS 1, messages on connections already made keep flowing for a while because they go directly between nodes, but the new subscriber cannot go through the steps of registering itself with the master and receiving the publisher's address (steps 2-4 of Week 1, Section 3.3), so it cannot connect. ROS 2 has no master that gathers connection information in one place. A new node advertises its start to the nodes of the same domain and makes connections itself from their responses, so there is no central node whose stopping blocks new connections.

   </details>

3. **Domain ID and ports:** Two robot teams in one laboratory share a network. Team A decides to use domain 3 and team B domain 4. Find the multicast ports of each domain and the unicast ports of the first ROS 2 process started on a team A PC.

   <details>
   <summary>Answer</summary>

   The multicast ports of domain $d$ are $7400 + 250d$ and the next number. Domain 3 gives $7400 + 750 = 8150$, so 8150 and 8151, and domain 4 gives $7400 + 1000 = 8400$, so 8400 and 8401. The first process on a team A PC is participant 0, so its unicast ports are $7410 + 750 + 0 = 8160$ and 8161. The ports of the two teams differ, so they do not find each other's nodes.

   </details>

4. **Deciding QoS compatibility:** For each pair, decide whether they connect and, if so, whether a late-joining subscriber receives earlier messages. (a) Publisher reliable and volatile, subscriber best effort and volatile (b) Publisher best effort and transient local, subscriber best effort and transient local (c) Publisher reliable and volatile, subscriber reliable and transient local

   <details>
   <summary>Answer</summary>

   (a) For reliability, the offer reliable is stricter than the request best effort, so it is compatible, and for durability both are volatile, so it is compatible. They connect, and only new messages are received. (b) Both are best effort for reliability and both are transient local for durability, so they connect, and the earlier messages kept by the publisher are also received. (c) Reliability is compatible, but for durability the subscriber requests transient local while the publisher offers volatile, which is incompatible. If even one policy is incompatible there is no connection, so they do not connect.

   </details>

5. **A LiDAR topic that does not connect:** The following subscriber does not receive the messages of the topic `/points`, which is published with the sensor data profile. Give the cause and the fix.

   ```cpp
   sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
     "/points", 10, callback);
   ```

   <details>
   <summary>Answer</summary>

   A QoS given only as the integer 10 is the default profile, so the subscriber requests reliable. The publisher offers best effort with the sensor data profile, so the offer is looser than the request and they do not connect. Changing the subscriber's QoS to `rclcpp::SensorDataQoS()` so that it requests best effort makes them connect. The cause can be confirmed by comparing the QoS of both sides with `ros2 topic info /points --verbose`.

   </details>

6. **From catkin to colcon:** Rewrite the following lines from the `CMakeLists.txt` of Week 5 for ROS 2 ament_cmake.

   ```cmake
   find_package(catkin REQUIRED COMPONENTS roscpp std_msgs)
   catkin_package()
   target_link_libraries(hello_dsc ${catkin_LIBRARIES})
   ```

   <details>
   <summary>Answer</summary>

   ```cmake
   find_package(ament_cmake REQUIRED)
   find_package(rclcpp REQUIRED)
   find_package(std_msgs REQUIRED)
   target_link_libraries(hello_dsc PUBLIC
     rclcpp::rclcpp ${std_msgs_TARGETS})
   install(TARGETS hello_dsc DESTINATION lib/${PROJECT_NAME})
   ament_package()
   ```

   `find_package(catkin REQUIRED COMPONENTS ...)` is split into one `find_package` per package, and roscpp is replaced by rclcpp. Linking uses CMake targets, and the message package uses `${std_msgs_TARGETS}`. `ament_package()` goes at the end of the file instead of `catkin_package()`. ROS 2 has no `devel` space, so the executable must be installed with `install(TARGETS ...)` for `ros2 run` to find it.

   </details>

7. **From a loop to a timer:** When the publisher of Week 5, written with a `while (ros::ok())` loop and `ros::Rate loop_rate(10)`, is ported to the rclcpp node of Section 6.1, what does each of the loop, `loop_rate.sleep()`, and `ros::spinOnce()` become?

   <details>
   <summary>Answer</summary>

   The body of the loop becomes the timer callback `on_timer`, and the repetition becomes `rclcpp::spin` processing the timer. The period of 0.1 seconds kept by `loop_rate.sleep()` is replaced by the period of `create_wall_timer(100ms, ...)`. `ros::spinOnce()`, which processed arrived callbacks, is no longer called separately, because `rclcpp::spin` processes timer and subscription callbacks together.

   </details>

8. **Callback groups and data races:** In the code of Section 7.3, if `group_2_` is not used and both timers are put into `group_1_`, how do the execution and the need for the mutex change?

   <details>
   <summary>Answer</summary>

   Both timers are in the same mutually exclusive group, so the two callbacks never run at the same time even with a multi-threaded executor. The two callbacks therefore never read and write `thread_num_test_` at the same time, and the mutex is not needed (keeping it is not wrong). Instead, if the 1 Hz callback takes long, the 10 Hz callback waits in the meantime, so the 10 Hz period can slip. This is the same behavior as the combination of `ros::Timer` and `ros::spin` in Week 7, Section 5.2.

   </details>

9. **Command-line arguments:** Write the ROS 2 command that runs the node that ROS 1 ran with a changed name as `rosrun hello_ros hello_dsc __name:=hello2`, naming it `hello2` and giving the parameter `prefix` the value `hi`.

   <details>
   <summary>Answer</summary>

   `ros2 run hello_ros hello_dsc --ros-args -r __node:=hello2 -p prefix:=hi`. ROS 2 arguments are placed after `--ros-args`, the node name is given with the `-r` flag and `__node`, and the parameter with the `-p` flag.

   </details>

10. **Autoware.ai and current Autoware:** Which components and packages of current Autoware take over the work of `ndt_matching` from Week 3, `pure_pursuit` from Week 12, and the CAN node from Week 14?

    <details>
    <summary>Answer</summary>

    The map matching of `ndt_matching` is done by `autoware_ndt_scan_matcher` in the Localization component, and its result is fused with the velocity from gyro odometry in `autoware_ekf_localizer`. The path following of `pure_pursuit` is done by `autoware_trajectory_follower_node` in the Control component, where pure pursuit can be chosen instead of MPC (the default) as the lateral controller and PID handles the longitudinal direction. The work of the CAN node is done by the Vehicle interface component. `autoware_raw_vehicle_cmd_converter` converts the control command into pedal and steering values, and a vehicle-specific interface node communicates with the vehicle.

    </details>

---

<br>

## References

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

# VIO 项目代码设计规范

> 本文档用于统一 VIO 项目的目录组织、C++ 编码风格、类与接口设计、数据结构、线程模型、配置管理、异常处理和代码提交规范。  
> 适用范围：项目中的 `include/`、`src/`、`QT/`、`config/`、`test/`、`examples/` 及 `CMakeLists.txt`。

## 项目设计目标

本项目以模块化、可维护、可扩展和便于调试为主要设计目标，整体参考 ORB-SLAM3 的模块组织方式，同时结合本项目的实现需求。

设计时遵循以下原则：

1. **职责单一**：一个类只负责一个明确的功能，不把系统调度、算法计算和界面显示混在一起。
2. **接口清晰**：模块之间通过明确的公共接口交互，避免直接访问其他模块的内部成员。
3. **数据所有权明确**：明确对象由谁创建、谁持有、谁销毁，避免悬空指针和重复释放。
4. **减少隐式状态**：重要状态应通过成员变量或函数参数表达，不依赖难以追踪的全局变量。
5. **优先复用已有模块**：相机模型、几何工具、优化因子等通用功能应集中实现，避免重复代码。
6. **便于测试**：算法模块尽量减少对 ROS、Qt 和具体数据集的依赖。
7. **循序渐进**：先保证接口和数据流正确，再进行性能优化。

## 技术与语言规范

- C++ 标准：**C++17**。
- 构建系统：CMake。
- 数学库：Eigen。
- 非线性优化：Ceres Solver。
- 图像处理：OpenCV。
- 可视化：Qt（界面层与算法层分离）。
- 配置文件：YAML。
- 代码注释、日志和文档以中文或简洁英文为主，术语保持统一。

除非有明确理由，不要为了使用新语法而增加代码复杂度。公共接口应优先考虑可读性和稳定性。

## 目录组织规范

建议采用以下目录职责划分：

```text
VIO/
├── CMakeLists.txt
├── README.md
├── config/                 # YAML 配置文件
├── include/                # 公共头文件
│   ├── CameraModels/
│   └── ...
├── src/                    # 算法与系统实现
│   ├── CameraModels/
│   └── ...
├── QT/                     # Qt 界面相关代码
├── Vocabulary/             # ORB 词袋文件
├── Thirdparty/             # 第三方依赖（如项目确实需要）
├── test/                   # 单元测试和模块测试
├── examples/               # 示例程序
├── build/                  # CMake 构建目录，不提交
├── bin/                    # 可执行文件，不提交
└── lib/                    # 项目生成的库文件，不提交
```

### 目录职责

| 目录 | 职责 | 约束 |
| :--- | :--- | :--- |
| `include/` | 对外接口、类声明、数据结构声明 | 不放置大型函数实现 |
| `src/` | 算法实现、系统模块实现 | 按功能模块分目录 |
| `src/CameraModels/` | 相机模型实现 | 不承担图像读取或系统调度 |
| `QT/` | Qt 窗口、控件、显示适配 | 不在界面类中实现 SLAM/VIO 核心算法 |
| `config/` | 相机、IMU、特征提取等参数 | 参数应有明确单位和含义 |
| `Thirdparty/` | 随仓库维护的第三方依赖 | 与项目自有源码和构建产物分离 |
| `test/` | 单元测试、模块测试 | 测试代码不混入核心实现 |
| `examples/` | 独立示例程序 | 不复制核心算法实现 |
| `build/`、`bin/`、`lib/` | 编译与链接输出产物 | 统一不提交到 Git |

如果项目当前尚未创建某个目录，不需要为了符合目录树而提前创建空目录。只有出现对应功能时再增加。

## 文件命名规范

### 文件名

- C++ 头文件统一使用 `.h`。
- C++ 源文件统一使用 `.cc`。
- 同一项目内不得无理由混用 `.cpp`、`.cc`。
- 文件名使用与核心类一致的名称，采用大驼峰命名。

示例：

```text
System.h
System.cc
Tracking.h
Tracking.cc
Frame.h
Frame.cc
KeyFrame.h
KeyFrame.cc
IMUPreintegration.h
IMUPreintegration.cc
```

### 目录名

新增模块目录统一使用大驼峰命名：

```text
CameraModels/
```

既有目录 `QT/` 为历史约定名称，保持原状以免破坏现有构建脚本；不要为同一模块同时创建含义重复的目录，例如 `Camera/`、`CameraModel/`、`CameraModels/` 并存。

## 命名规范

本项目整体命名风格统一参考 ORB-SLAM3，并对局部不统一处（如函数大小写、头文件保护宏、枚举作用域）做明确收口。

### 类名与结构体名

项目不使用自定义 namespace（如 `namespace VIO`）；仅在确实出现外部符号冲突等明确必要性时，经规范变更后才可引入。类名与结构体名使用大驼峰命名（PascalCase），名称应表达对象的职责。

```cpp
class System;
class Tracking;
class Frame;
class KeyFrame;
class MapPoint;
class GeometricCamera;
class KannalaBrandt8;
class Pinhole;
```

### 函数名

全项目统一使用大驼峰命名（ORB-SLAM3 原版在 `CameraModels` 等处存在少量小驼峰混用，本项目统一收口为大驼峰）。函数名应体现动作或结果。

```cpp
bool Initialize();
void Track();
bool IsInFrustum(const MapPoint& mapPoint);
Eigen::Vector2d Project(const Eigen::Vector3d& point) const;
```

避免使用含义不清晰的名称：

```cpp
void Do();
void Process2();
bool Check();
```

### 局部变量与函数参数

普通局部变量和函数参数统一采用小驼峰命名：

```cpp
double timestamp = 0.0;
Eigen::Vector3d position = Eigen::Vector3d::Zero();
cv::Mat image;
int featureCount = 0;
```

**数学符号例外**：遵循 SLAM 惯例，旋转矩阵、变换矩阵与三维点允许以大写字母开头（如 `Rwb`、`Twb`、`Tbc`、`Tcw`、`Pw`、`Pc`），平移向量和四元数保持小写开头（如 `twb`、`qwb`）。

### 成员变量

成员变量统一采用 **ORB-SLAM3 风格：`m` + 类型前缀 + 大驼峰**，不得在同一个类中混用其他命名规则：

| 前缀 | 含义 | 示例 |
| :--- | :--- | :--- |
| `m` | 通用对象、图像、时间戳、矩阵/位姿、互斥锁等 | `mTimestamp`、`mImage`、`mTcw` |
| `mn` | 整型计数、索引或 ID | `mnFeatures`、`mnId` |
| `mb` | 布尔状态 | `mbInitialized`、`mbHasImu` |
| `mf` | `float` 标量 | `mfScaleFactor` |
| `mp` | 裸指针或智能指针 | `mpCamera` |
| `mv` | `std::vector` 容器 | `mvKeys` |
| `ml` | `std::list` 容器 | `mlRelativeFramePoses` |
| `mm` | `std::map` / `std::unordered_map` 容器 | `mmObservations` |
| `ms` | `std::string` 或 `std::set` | `msVocabularyPath` |

```cpp
class Frame {
private:
    double mTimestamp = 0.0;
    cv::Mat mImage;
    int mnFeatures = 0;
    bool mbInitialized = false;
    GeometricCamera* mpCamera = nullptr;
};
```

### 常量与枚举

编译期常量优先使用 `constexpr`，命名采用 `k` + 大驼峰（避免使用无作用域宏定义数值常量）：

```cpp
constexpr int kDefaultFeatureCount = 1000;
constexpr double kMaxReprojectionError = 5.0;
```

枚举使用 `enum class` 避免枚举值污染全局命名空间，枚举值统一使用大驼峰，与类名及 YAML 配置值保持一致：

```cpp
enum class CameraType {
    Pinhole,
    KannalaBrandt8
};
```

### 布尔变量

- **局部变量与函数参数**：使用 `is`、`has`、`use`、`enable` 等前缀（小驼峰）：

```cpp
bool isInitialized = false;
bool hasImu = false;
bool useStereo = false;
```

- **成员变量**：统一使用 `mb` 前缀 + 语义词（大驼峰）：

```cpp
bool mbInitialized = false;
bool mbHasImu = false;
bool mbUseStereo = false;
```

避免使用 `flag1`、`state2` 等无法表达语义的名称。

## 头文件与源文件规范

### 头文件

头文件应包含类声明、必要的数据类型和简洁的内联函数。头文件保护宏统一使用 `VIO_<FILENAME>_H` 格式，尽可能使用前置声明以减少头文件依赖。

```cpp
#ifndef VIO_FRAME_H
#define VIO_FRAME_H

#include <Eigen/Core>
#include <opencv2/core.hpp>

class GeometricCamera;

class Frame {
public:
    /**
     * @brief 构造默认空帧，成员变量保持安全初始状态。
     */
    Frame();

    /**
     * @brief 销毁帧对象（不释放非本类持有的相机模型指针）。
     */
    ~Frame() = default;

    /**
     * @brief 判断当前帧是否包含有效图像数据。
     * @return 图像非空时返回 true，否则返回 false。
     */
    bool IsValid() const;

private:
    double mTimestamp = 0.0;
    cv::Mat mImage;
    int mnFeatures = 0;
    GeometricCamera* mpCamera = nullptr;
};

#endif  // VIO_FRAME_H
```

### 源文件

源文件负责函数实现，并显式包含所需头文件（成员函数说明统一写在对应 `.h` 声明处；仅在 `.cc` 内定义的文件局部辅助函数须在定义处补齐 Doxygen 注释）：

```cpp
#include "Frame.h"

Frame::Frame() = default;

bool Frame::IsValid() const {
    return !mImage.empty();
}
```

### Include 顺序

建议按以下顺序组织：

1. 当前源文件对应的头文件；
2. 项目内部头文件；
3. 第三方库头文件；
4. C++ 标准库头文件。

删除不再使用的 `#include`，避免无意义的依赖传播。

## 类设计规范

### 单一职责

一个类只管理一种核心职责。例如：

| 类 | 核心职责 |
| :--- | :--- |
| `System` | 系统初始化、模块组织、对外接口和运行流程调度 |
| `Tracking` | 当前帧跟踪、位姿估计、跟踪状态管理 |
| `Frame` | 单帧图像、时间戳、特征和观测数据 |
| `KeyFrame` | 关键帧数据及其关联关系 |
| `Map` | 地图中的关键帧和地图点管理 |
| `MapPoint` | 三维地图点及其观测信息 |
| `GeometricCamera` | 相机模型公共接口 |
| `Pinhole` | 针孔相机投影与反投影 |
| `KannalaBrandt8` | Kannala-Brandt 8 参数鱼眼模型投影与反投影 |
| `IMUPreintegration` | IMU 测量预积分 |
| `Viewer` | 可视化数据组织与显示调度 |

不要让 `Frame` 负责读取整个数据集，也不要让 Qt 窗口直接执行后端优化。

### 访问权限

- 数据成员默认放在 `private`。
- 外部需要访问的数据通过明确的接口提供。
- 只读访问函数应添加 `const`。
- 不要为了方便而大量公开成员变量。

```cpp
class Frame {
public:
    /**
     * @brief 获取当前帧的时间戳。
     * @return 时间戳数值，单位为秒（s）。
     */
    double GetTimestamp() const;

private:
    double mTimestamp = 0.0;
};
```

### 构造与析构

- 对象必须在构造后处于可预测的状态。
- 成员变量应在类内或初始化列表中初始化。
- 基类需要通过基类指针销毁派生对象时，析构函数应声明为 `virtual`。
- 资源管理优先使用 RAII，不手动管理不必要的裸指针。

### 继承与多态

只有存在明确的“属于一种”关系时才使用继承。相机模型适合使用统一抽象接口：

```cpp
class GeometricCamera {
public:
    /**
     * @brief 虚析构函数，确保经由基类指针正确释放派生相机模型。
     */
    virtual ~GeometricCamera() = default;

    /**
     * @brief 将相机坐标系下的三维点投影到图像平面（纯数学计算，贴近 ORB-SLAM3 风格）。
     * @param point 相机坐标系下的三维点，单位为米（m）。
     * @pre point.z() > 0 且入射角位于当前相机模型的有效视场内，由调用方负责前置检查。
     * @return 投影后的像素坐标（pixel）。
     */
    virtual Eigen::Vector2d Project(
        const Eigen::Vector3d& point) const = 0;

    /**
     * @brief 将二维像素坐标反投影为相机坐标系下的射线方向向量（纯数学计算）。
     * @param pixel 图像像素坐标，单位为像素（pixel）。
     * @pre pixel 位于相机模型的有效成像区域内，由调用方负责前置检查。
     * @return 相机坐标系下的三维方向向量（具体归一化约定由派生类注释说明）。
     */
    virtual Eigen::Vector3d Unproject(
        const Eigen::Vector2d& pixel) const = 0;
};
```

具体相机模型实现各自的投影和反投影，不应在基类中堆积针对不同模型的条件分支。

## C++ 编码规范

### 类型与自动类型推导

- 优先使用明确、准确的类型。
- `auto` 适合类型冗长且含义明确的场景。
- 不要在影响阅读的地方滥用 `auto`。
- 尺寸、索引等应选择合适的无符号或有符号类型，并注意类型转换。

### 参数传递

- 基本类型通常按值传递。
- 较大的只读对象使用 `const T&`。
- 需要修改调用者对象时使用 `T&`。
- 所有权转移使用智能指针或移动语义表达。

```cpp
void ProcessImage(const cv::Mat& image);
void UpdatePose(const Eigen::Isometry3d& pose);
void SetTimestamp(double timestamp);
```

### 智能指针

优先使用：

- `std::unique_ptr`：唯一所有权；
- `std::shared_ptr`：确实需要共享所有权；
- `std::weak_ptr`：观察共享对象，避免循环引用。

不要仅仅因为“方便”就把所有对象都改成 `shared_ptr`。对于不转移所有权的函数参数，优先使用引用或指针。

### const 正确性

不修改对象状态的成员函数应添加 `const`：

```cpp
bool IsInitialized() const;
Eigen::Vector3d GetPosition() const;
```

不修改的参数应尽可能声明为 `const`。

### 错误处理

- 常规业务接口（文件读取、配置解析、相机初始化、跟踪流程、优化求解等）应明确表达失败方式：返回 `bool`、状态枚举、`std::optional` 或异常。
- **底层纯数学接口例外**：与 ORB-SLAM3 保持一致、高频调用的纯数学函数（如 `GeometricCamera::Project()` / `Unproject()`）可直接返回计算结果而不附加状态返回值，但必须在函数注释中通过 `@pre` 明确写出前置条件，**由调用方在调用前完成有效性检查**。
- 不允许静默忽略关键错误。
- 错误信息应包含日志级别、模块标识、操作和必要上下文。

```cpp
if (image.empty()) {
    std::cerr << "[ERROR][Tracking] Input image is empty." << std::endl;
    return false;
}
```

不要用异常处理正常的算法分支，例如特征点数量不足。异常更适合表示无法正常继续的错误状态。

## SLAM/VIO 数据与坐标系规范

坐标系和变换方向必须在变量名、注释或接口文档中明确，不能依赖猜测。

### 坐标系命名

建议统一使用：

- `W`：世界坐标系（World）；
- `B`：IMU/机体坐标系（Body）；
- `C`：相机坐标系（Camera）。

例如：

- `Twb`：将 B 系坐标变换到 W 系；
- `Tbc`：将 C 系坐标变换到 B 系；
- `Tcw`：将 W 系坐标变换到 C 系。

本项目统一采用**列向量右乘**约定（下标相消规则）：

$$\mathbf{p}_w = \mathbf{T}_{wb}\mathbf{p}_b, \quad \mathbf{T}_{wc} = \mathbf{T}_{wb}\mathbf{T}_{bc}, \quad \mathbf{T}_{cw} = \mathbf{T}_{wc}^{-1}$$

若优化模块涉及李群李代数增量更新，必须在对应残差与流形参数化注释中显式写明采用左扰动还是右扰动，严禁混用。

### 变换表达

建议使用 Eigen 的明确类型：

```cpp
Eigen::Matrix3d Rwb = Eigen::Matrix3d::Identity();
Eigen::Vector3d twb = Eigen::Vector3d::Zero();
Eigen::Isometry3d Twb = Eigen::Isometry3d::Identity();
Eigen::Quaterniond qwb = Eigen::Quaterniond::Identity();
```

不要使用没有坐标系含义的名称，例如 `R1`、`T2`、`pose3`。

### 单位规范

| 数据 | 单位 |
| :--- | :--- |
| 时间戳 | 秒（s），除非数据源接口另有明确约定 |
| 位置 | 米（m） |
| 速度 | 米/秒（m/s） |
| 加速度 | 米/秒平方（m/s²） |
| 角速度 | 弧度/秒（rad/s） |
| 角度 | 弧度（rad） |
| 图像坐标 | 像素（pixel） |

读取数据集时，应在数据入口处完成单位检查和必要转换，不要让单位转换散落在算法内部。

### 时间戳与传感器同步

- 图像和 IMU 时间戳必须使用一致的时间基准。
- 明确时间戳单位，避免纳秒、微秒和秒混用。
- IMU 预积分必须使用真实采样间隔 `dt`。
- 不得通过固定帧率假设替代实际时间戳，除非该模式被明确设计并记录。

## 相机模型规范

所有相机模型应遵循统一接口，至少明确：

- 三维点到二维像素的投影；
- 二维像素到相机射线的反投影；
- 内参参数的访问和存储；
- 畸变参数的定义及顺序；
- 有效视场或有效成像范围；
- 初始化阶段的参数合法性检查。

具体模型（例如 `Pinhole`、`KannalaBrandt8`）只负责模型本身的数学计算。配置文件解析由配置模块负责，图像去畸变和特征提取由相应模块负责。

`Project()` 与 `Unproject()` 采用纯数学接口风格（直接返回向量，与 ORB-SLAM3 一致），必须在注释中写明输入输出坐标系、单位和前置条件；调用方在投影或反投影前必须先完成合法性检查（例如深度与视场判断）：

```cpp
// 调用纯数学投影前，由调用方先检查深度等前置条件
if (pointCam.z() <= 0.0) {
    return false;
}
Eigen::Vector2d pixel = mpCamera->Project(pointCam);
```

## 优化与残差设计规范

优化相关代码应尽量做到“残差定义、参数块、求解配置”相互独立。

- 每种残差或因子使用独立类或明确的函数对象。
- 在注释中说明残差的数学含义。
- 明确参数块顺序、维度和流形约束。
- 明确噪声协方差、信息矩阵和权重的含义。
- 鲁棒核函数的使用应有明确目的。
- 求解后必须检查优化结果和数值有效性。

例如重投影残差应说明：

$$\mathbf{r} = \mathbf{z} - \pi(\mathbf{T}_{cw}\mathbf{P}_w)$$

其中，$\mathbf{z}$ 是观测像素，$\pi(\cdot)$ 是相机投影函数，$\mathbf{P}_w$ 是世界坐标系下的三维点。

不要在残差内部隐式读取全局配置或修改地图状态。优化器负责计算，调用模块负责应用优化结果。

## 并发与线程安全

如果系统使用 Tracking、LocalMapping、LoopClosing、Viewer 等并发模块：

1. 明确每个线程负责的数据和操作。
2. 共享数据必须定义访问规则。
3. 使用互斥锁保护共享状态，锁的范围应尽可能小。
4. 不要在持锁期间执行耗时的图像处理、优化或界面刷新。
5. 注意锁顺序，避免死锁。
6. 线程退出时应正确停止并 `join`。
7. 不要从算法线程直接操作 Qt 界面控件，应通过 Qt 信号槽或线程安全的数据传递机制更新界面。

每个共享容器都应明确：谁写入、谁读取、是否允许并发访问。

## 配置文件规范

所有可调参数尽量集中在 YAML 配置文件中，不要在算法代码中散落大量魔法数字。

配置参数应包含：

- 清晰的参数名称；
- 明确的单位；
- 合理的默认值；
- 合法范围或约束；
- 必要的注释。

示例：

```yaml
Camera:
  Model: "KannalaBrandt8"  # 可选值: "Pinhole", "KannalaBrandt8"
  Width: 512               # 图像宽度，单位: pixel，范围: > 0
  Height: 512              # 图像高度，单位: pixel，范围: > 0
  FPS: 20.0                # 相机帧率，单位: Hz，范围: > 0

ORB:
  Features: 1000           # 每帧提取特征点上限，单位: 个，范围: > 0
  ScaleFactor: 1.2         # 图像金字塔缩放因子，无量纲，范围: > 1.0
  Levels: 8                # 图像金字塔层数，单位: 层，范围: >= 1

IMU:
  Frequency: 200.0         # IMU 采样频率，单位: Hz，范围: > 0
  GyroNoise: 0.001         # 陀螺仪白噪声密度，单位: rad/s/sqrt(Hz)，范围: > 0
  AccNoise: 0.01           # 加速度计白噪声密度，单位: m/s^2/sqrt(Hz)，范围: > 0
```

配置加载应集中在配置模块（例如 `Settings`）中。加载后应进行完整性和合法性检查，并向其他模块提供类型明确的参数接口。

## 日志与调试规范

日志统一采用 `[LEVEL][Module] message` 格式，重要状态变化应有记录。

建议区分：

- `INFO`：初始化成功、模块启动、关键流程状态；
- `WARN`：可恢复异常、数据质量异常；
- `ERROR`：模块初始化失败、关键数据无效、算法无法继续；
- `DEBUG`：仅用于开发阶段的详细调试信息。

避免在高频循环中无条件输出大量日志。性能评估时应控制日志输出，避免日志本身影响运行速度。

## Qt 与算法模块边界

Qt 只负责界面和交互，不应成为核心算法的依赖。

推荐数据流：

```text
数据输入
   |
   v
System / Tracking
   |
   +------> LocalMapping / Backend
   |
   +------> 可视化数据接口
                    |
                    v
                 Qt Viewer
```

约束：

- 核心算法模块不得依赖 `QWidget` 等界面类型。
- Viewer 接收可视化所需的数据快照，不直接修改核心地图。
- 跨线程更新界面使用信号槽或安全的数据队列。
- 界面刷新频率与算法运行频率可以不同。
- 界面关闭时应正确通知后台线程退出。

## 注释与文档规范

行内注释应解释“为什么这样做”和“数学含义”，而不是重复代码本身。

适合写行内注释的内容：

- 坐标系定义和变换方向；
- 公式、残差和雅可比的数学含义；
- 算法选择原因；
- 参数单位和约束；
- 线程安全要求；
- 不明显的边界条件。

### 函数注释要求

- **每个函数都必须添加注释，明确说明该函数的作用。**
- 成员函数的 Doxygen 注释统一写在头文件（`.h`）声明处；仅在源文件（`.cc`）中定义的文件局部辅助函数，写在函数定义处，避免双份注释失步。
- 函数注释应说明函数的主要职责，而不是简单重复函数名称。
- 对于有参数的函数，应说明参数的含义、单位及必要的约束。
- 对于有返回值的函数，应说明返回值的含义。
- 对于纯数学接口（如 `Project()` / `Unproject()`），必须使用 `@pre` 写明前置条件，明确由调用方负责输入合法性检查。
- 对于涉及坐标变换、数学计算、优化残差的函数，应说明相关数学意义、坐标系及计算约定。
- 对于构造函数、析构函数、简单 Getter/Setter，也应有简洁的功能说明。
- 修改函数实现时，如果函数功能、参数或前置条件发生变化，必须同步更新注释。

推荐使用 Doxygen 风格：

```cpp
/**
 * @brief 将相机坐标系下的三维点投影到图像平面（纯数学计算）。
 * @param point 相机坐标系下的三维点，单位为米（m）。
 * @pre point.z() > 0 且入射角位于当前相机模型的有效视场内，由调用方负责检查。
 * @return 投影后的像素坐标（pixel）。
 */
Eigen::Vector2d Project(const Eigen::Vector3d& point) const;
```

## 测试规范

新增模块应尽量提供对应测试。建议按以下层次组织：

1. **单元测试**：验证单个类或函数的输入输出。
2. **模块测试**：验证相机、特征、IMU 预积分、优化等模块协作。
3. **数据集测试**：在 TUM-VI 等数据集上验证完整流程。
4. **回归测试**：修改算法后，对比修改前后的结果，防止已有功能退化。

重点测试：

- 相机投影与反投影的一致性；
- 坐标变换正反方向；
- IMU 预积分的时间间隔和单位；
- 配置缺失、参数越界和文件读取失败；
- 优化前后的残差变化；
- 线程退出和资源释放；
- 不同数据序列下的轨迹稳定性。

测试结果应记录配置文件、数据集序列、运行参数和评估指标，确保结果可复现。

## CMake 规范

- 使用 `target_include_directories()` 管理头文件路径。
- 使用 `target_link_libraries()` 管理依赖。
- 优先使用 `find_package()` 查找系统依赖。
- 不要在多个目录重复硬编码相同依赖路径。
- 核心算法、Qt 界面和测试程序应尽量拆分为独立 target。
- 新增 `.cc` 文件后，必须同步更新对应的 CMake 源文件列表。
- 编译选项尽量按 target 设置，避免无差别影响第三方库。

示例：

```cmake
target_compile_features(vio_core PUBLIC cxx_std_17)

target_include_directories(vio_core
    PUBLIC
        ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(vio_core
    PUBLIC
        Eigen3::Eigen
        ${OpenCV_LIBS}
        Ceres::ceres
)
```

具体 target 名称和依赖应以项目实际 CMake 配置为准。

## Git 与提交规范

### 分支管理

建议：

- `main`：稳定、可运行版本；
- `dev`：日常开发集成；
- `feature/<name>`：功能开发；
- `fix/<name>`：问题修复。

个人小项目可根据实际情况简化分支，但应避免直接把未验证的大量改动提交到稳定分支。

### Commit 信息

提交信息采用简洁、明确的格式：

```text
feat: add KannalaBrandt8 camera model
fix: correct IMU timestamp conversion
refactor: separate camera model interface
test: add camera projection tests
docs: update code design specification
build: update CMake dependencies
```

### 不应提交的文件

`lib/` 统一只存放项目编译生成的库文件且不提交；需要随仓库维护的第三方库应统一放入 `Thirdparty/`。通常不提交：

```gitignore
build/
bin/
lib/
*.o
*.a
*.so
*.d
*.log
.idea/
.vscode/
.DS_Store
```

提交前至少执行：

```bash
git status
git diff
cmake --build build -j$(nproc)
```

## 新增模块的开发流程

新增一个类或模块时，建议按以下顺序执行：

1. 明确模块职责，以及它不负责的内容。
2. 确定输入、输出、坐标系、单位和数据所有权。
3. 设计头文件接口与 Doxygen 注释，再编写源文件实现。
4. 检查是否能复用已有类，避免重复实现。
5. 增加参数合法性检查和必要日志。
6. 编写单元测试或最小可运行示例。
7. 更新 CMake 文件。
8. 编译并运行测试。
9. 检查线程安全、资源释放和接口依赖。
10. 更新必要文档并提交 Git。

## Code Review 检查清单

每次提交或合并代码前，检查以下事项：

- [ ] 类和函数职责是否清晰？
- [ ] 是否未擅自引入 `namespace VIO`？
- [ ] 命名是否符合统一的 ORB-SLAM3 风格（`m`/`mn`/`mb`/`mf`/`mp`/`mv` 等成员变量前缀与大驼峰函数名）？
- [ ] 每个函数是否都已编写 Doxygen 注释（含纯数学接口的 `@pre` 前置条件）？
- [ ] 头文件是否存在不必要的依赖？
- [ ] 是否存在重复代码或过度复杂的抽象？
- [ ] 是否明确对象所有权和生命周期？
- [ ] 常规接口是否明确返回错误状态；调用纯数学接口前是否已完成前置检查？
- [ ] 坐标系、变换方向（右乘约定）和单位是否明确？
- [ ] 是否存在未初始化变量或潜在越界？
- [ ] 是否存在数据竞争、死锁或线程退出问题？
- [ ] 是否添加或更新了测试？
- [ ] CMake 是否包含新增源文件和依赖？
- [ ] 是否产生了不应提交的构建产物（包括 `build/`、`bin/`、`lib/`）？
- [ ] 文档和注释是否与实际代码一致？

## 规范变更原则

本规范是项目协作和长期维护的基础。需要调整规范时：

1. 先说明当前规范存在的问题；
2. 给出调整理由和影响范围；
3. 确保新规范在整个项目中保持一致；
4. 必要时分阶段迁移旧代码；
5. 更新本文档，避免规范与代码长期不一致。

**最终原则：代码首先要正确，其次要清晰，再考虑性能和抽象。不要为了形式上的统一牺牲算法正确性，也不要为了短期开发速度破坏模块边界。**
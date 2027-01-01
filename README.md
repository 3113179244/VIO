# VIO 项目代码设计规范

> 本文档用于统一 VIO 项目的目录组织、C++
> 编码风格、类与接口设计、数据结构、线程模型、配置管理、异常处理和代码提交规范。\
> 适用范围：项目中的 `src/`、`include/`、`QT/`、`config/` 及测试代码。

## 1. 项目设计目标

本项目以模块化、可维护、可扩展和便于调试为主要设计目标，整体参考
ORB-SLAM3 的模块组织方式，同时结合本项目的实现需求。

设计时遵循以下原则：

1.  **职责单一**：一个类只负责一个明确的功能，不把系统调度、算法计算和界面显示混在一起。
2.  **接口清晰**：模块之间通过明确的公共接口交互，避免直接访问其他模块的内部成员。
3.  **数据所有权明确**：明确对象由谁创建、谁持有、谁销毁，避免悬空指针和重复释放。
4.  **减少隐式状态**：重要状态应通过成员变量或函数参数表达，不依赖难以追踪的全局变量。
5.  **优先复用已有模块**：相机模型、几何工具、优化因子等通用功能应集中实现，避免重复代码。
6.  **便于测试**：算法模块尽量减少对 ROS、Qt 和具体数据集的依赖。
7.  **循序渐进**：先保证接口和数据流正确，再进行性能优化。

## 2. 技术与语言规范

-   C++ 标准：**C++17**。
-   构建系统：CMake。
-   数学库：Eigen。
-   非线性优化：Ceres Solver。
-   图像处理：OpenCV。
-   可视化：Qt（界面层与算法层分离）。
-   配置文件：YAML。
-   代码注释、日志和文档以中文或简洁英文为主，术语保持统一。

除非有明确理由，不要为了使用新语法而增加代码复杂度。公共接口应优先考虑可读性和稳定性。

## 3. 目录组织规范

建议采用以下目录职责划分：

``` text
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

### 3.1 目录职责

  目录                  职责                             约束
  --------------------- -------------------------------- ------------------------------------
  `include/`            对外接口、类声明、数据结构声明   不放置大型函数实现
  `src/`                算法实现、系统模块实现           按功能模块分目录
  `src/CameraModels/`   相机模型实现                     不承担图像读取或系统调度
  `QT/`                 Qt 窗口、控件、显示适配          不在界面类中实现 SLAM/VIO 核心算法
  `config/`             相机、IMU、特征提取等参数        参数应有明确单位和含义
  `test/`               单元测试、模块测试               测试代码不混入核心实现
  `examples/`           独立示例程序                     不复制核心算法实现

如果项目当前尚未创建某个目录，不需要为了符合目录树而提前创建空目录。只有出现对应功能时再增加。

## 4. 文件命名规范

### 4.1 文件名

-   C++ 头文件统一使用 `.h`。
-   C++ 源文件统一使用 `.cc`。
-   同一项目内不得无理由混用 `.cpp`、`.cc`。
-   文件名使用与核心类一致的名称，采用大驼峰命名。

示例：

``` text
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

### 4.2 目录名

模块目录使用大驼峰命名：

``` text
CameraModels/
```

不要为同一模块同时创建含义重复的目录，例如
`Camera/`、`CameraModel/`、`CameraModels/` 并存。

## 5. 命名规范

### 5.1 类名与结构体名

项目默认不使用自定义 namespace，确实有必要时才使用。使用大驼峰命名（PascalCase），名称应表达对象的职责。

``` cpp
class System;
class Tracking;
class Frame;
class KeyFrame;
class MapPoint;
class GeometricCamera;
class KannalaBrandt8;
class Pinhole;
```

### 5.2 函数名

使用大驼峰命名，与项目整体风格保持一致。函数名应体现动作或结果。

``` cpp
bool Initialize();
void Track();
bool IsInFrustum(const MapPoint& mapPoint);
Eigen::Vector2d Project(const Eigen::Vector3d& point);
```

避免使用含义不清晰的名称：

``` cpp
void Do();
void Process2();
bool Check();
```

### 5.3 变量名

普通局部变量和函数参数采用小驼峰命名：

``` cpp
double timestamp;
Eigen::Vector3d position;
cv::Mat image;
int featureCount;
```

成员变量应统一采用项目既定风格。若沿用 ORB-SLAM 风格，可使用 `m` 前缀：

``` cpp
class Frame {
private:
    double mTimestamp;
    cv::Mat mImage;
    int mnFeatures;
};
```

一旦项目确定成员变量风格，新增代码必须保持一致，不得在同一个类中混用多套规则。

### 5.4 常量与枚举

编译期常量优先使用 `constexpr`：

``` cpp
constexpr int kDefaultFeatureCount = 1000;
constexpr double kMaxReprojectionError = 5.0;
```

枚举使用 `enum class`，避免枚举值污染外部命名空间：

``` cpp
enum class CameraType {
    PINHOLE,
    KANNALA_BRANDT8
};
```

### 5.5 布尔变量

布尔变量使用 `is`、`has`、`use`、`enable` 等前缀：

``` cpp
bool isInitialized;
bool hasImu;
bool useStereo;
```

避免使用 `flag1`、`state2` 等无法表达语义的名称。

## 6. 头文件与源文件规范

### 6.1 头文件

头文件应包含类声明、必要的数据类型和简洁的内联函数。尽可能使用前置声明，减少头文件之间的依赖。

``` cpp
#ifndef VIO_FRAME_H
#define VIO_FRAME_H

#include <Eigen/Core>
#include <opencv2/core.hpp>

namespace VIO {

class GeometricCamera;

class Frame {
public:
    Frame();
    ~Frame() = default;

    bool IsValid() const;

private:
    double mTimestamp = 0.0;
    cv::Mat mImage;
};

}  // namespace VIO

#endif  // VIO_FRAME_H
```

### 6.2 源文件

源文件负责函数实现，并显式包含所需头文件：

``` cpp
#include "Frame.h"

namespace VIO {

Frame::Frame() = default;

bool Frame::IsValid() const {
    return !mImage.empty();
}

}  // namespace VIO
```

### 6.3 Include 顺序

建议按以下顺序组织：

1.  当前源文件对应的头文件；
2.  项目内部头文件；
3.  第三方库头文件；
4.  C++ 标准库头文件。

删除不再使用的 `#include`，避免无意义的依赖传播。

## 7. 类设计规范

### 7.1 单一职责

一个类只管理一种核心职责。例如：

  类                    核心职责
  --------------------- ----------------------------------------------
  `System`              系统初始化、模块组织、对外接口和运行流程调度
  `Tracking`            当前帧跟踪、位姿估计、跟踪状态管理
  `Frame`               单帧图像、时间戳、特征和观测数据
  `KeyFrame`            关键帧数据及其关联关系
  `Map`                 地图中的关键帧和地图点管理
  `MapPoint`            三维地图点及其观测信息
  `GeometricCamera`     相机模型公共接口
  `Pinhole`             针孔相机投影与反投影
  `KannalaBrandt8`      Kannala-Brandt 8 参数鱼眼模型投影与反投影
  `IMUPreintegration`   IMU 测量预积分
  `Viewer`              可视化数据组织与显示调度

不要让 `Frame` 负责读取整个数据集，也不要让 Qt 窗口直接执行后端优化。

### 7.2 访问权限

-   数据成员默认放在 `private`。
-   外部需要访问的数据通过明确的接口提供。
-   只读访问函数应添加 `const`。
-   不要为了方便而大量公开成员变量。

``` cpp
class Frame {
public:
    double GetTimestamp() const;

private:
    double mTimestamp = 0.0;
};
```

### 7.3 构造与析构

-   对象必须在构造后处于可预测的状态。
-   成员变量应在类内或初始化列表中初始化。
-   基类需要通过基类指针销毁派生对象时，析构函数应声明为 `virtual`。
-   资源管理优先使用 RAII，不手动管理不必要的裸指针。

### 7.4 继承与多态

只有存在明确的"属于一种"关系时才使用继承。相机模型适合使用统一抽象接口：

``` cpp
class GeometricCamera {
public:
    virtual ~GeometricCamera() = default;

    virtual Eigen::Vector2d Project(
        const Eigen::Vector3d& point) const = 0;

    virtual Eigen::Vector3d Unproject(
        const Eigen::Vector2d& pixel) const = 0;
};
```

具体相机模型实现各自的投影和反投影，不应在基类中堆积针对不同模型的条件分支。

## 8. C++ 编码规范

### 8.1 类型与自动类型推导

-   优先使用明确、准确的类型。
-   `auto` 适合类型冗长且含义明确的场景。
-   不要在影响阅读的地方滥用 `auto`。
-   尺寸、索引等应选择合适的无符号或有符号类型，并注意类型转换。

### 8.2 参数传递

-   基本类型通常按值传递。
-   较大的只读对象使用 `const T&`。
-   需要修改调用者对象时使用 `T&`。
-   所有权转移使用智能指针或移动语义表达。

``` cpp
void ProcessImage(const cv::Mat& image);
void UpdatePose(const Eigen::Isometry3d& pose);
void SetTimestamp(double timestamp);
```

### 8.3 智能指针

优先使用：

-   `std::unique_ptr`：唯一所有权；
-   `std::shared_ptr`：确实需要共享所有权；
-   `std::weak_ptr`：观察共享对象，避免循环引用。

不要仅仅因为"方便"就把所有对象都改成
`shared_ptr`。对于不转移所有权的函数参数，优先使用引用或指针。

### 8.4 const 正确性

不修改对象状态的成员函数应添加 `const`：

``` cpp
bool IsInitialized() const;
Eigen::Vector3d GetPosition() const;
```

不修改的参数应尽可能声明为 `const`。

### 8.5 错误处理

-   函数应明确表达失败方式：返回 `bool`、状态枚举、可选值或异常。
-   不允许静默忽略关键错误。
-   对文件读取、配置解析、相机初始化、优化求解等关键步骤进行检查。
-   错误信息应包含模块、操作和必要上下文。

``` cpp
if (image.empty()) {
    std::cerr << "[Tracking] Input image is empty." << std::endl;
    return false;
}
```

不要用异常处理正常的算法分支，例如特征点数量不足。异常更适合表示无法正常继续的错误状态。

## 9. SLAM/VIO 数据与坐标系规范

坐标系和变换方向必须在变量名、注释或接口文档中明确，不能依赖猜测。

### 9.1 坐标系命名

建议统一使用：

-   `W`：世界坐标系（World）；
-   `B`：IMU/机体坐标系（Body）；
-   `C`：相机坐标系（Camera）。

例如：

-   `Twb`：将 B 系坐标变换到 W 系；
-   `Tbc`：将 C 系坐标变换到 B 系；
-   `Tcw`：将 W 系坐标变换到 C 系。

必须在项目中统一采用一种变换记法，并在接口文档中明确矩阵左右乘约定。

### 9.2 变换表达

建议使用 Eigen 的明确类型：

``` cpp
Eigen::Matrix3d Rwb;
Eigen::Vector3d twb;
Eigen::Isometry3d Twb;
Eigen::Quaterniond qwb;
```

不要使用没有坐标系含义的名称，例如 `R1`、`T2`、`pose3`。

### 9.3 单位规范

  数据       单位
  ---------- -------------------------------------
  时间戳     秒（s），除非数据源接口另有明确约定
  位置       米（m）
  速度       米/秒（m/s）
  加速度     米/秒平方（m/s²）
  角速度     弧度/秒（rad/s）
  角度       弧度（rad）
  图像坐标   像素（pixel）

读取数据集时，应在数据入口处完成单位检查和必要转换，不要让单位转换散落在算法内部。

### 9.4 时间戳与传感器同步

-   图像和 IMU 时间戳必须使用一致的时间基准。
-   明确时间戳单位，避免纳秒、微秒和秒混用。
-   IMU 预积分必须使用真实采样间隔 `dt`。
-   不得通过固定帧率假设替代实际时间戳，除非该模式被明确设计并记录。

## 10. 相机模型规范

所有相机模型应遵循统一接口，至少明确：

-   三维点到二维像素的投影；
-   二维像素到相机射线的反投影；
-   内参参数的读取和存储；
-   畸变参数的定义及顺序；
-   有效视场或有效投影范围；
-   参数合法性检查。

具体模型（例如
`Pinhole`、`KannalaBrandt8`）只负责模型本身的数学计算。配置文件解析由配置模块负责，图像去畸变和特征提取由相应模块负责。

所有投影和反投影函数应在文档中写明输入输出坐标系、单位和失败条件。

## 11. 优化与残差设计规范

优化相关代码应尽量做到"残差定义、参数块、求解配置"相互独立。

-   每种残差或因子使用独立类或明确的函数对象。
-   在注释中说明残差的数学含义。
-   明确参数块顺序、维度和流形约束。
-   明确噪声协方差、信息矩阵和权重的含义。
-   鲁棒核函数的使用应有明确目的。
-   求解后必须检查优化结果和数值有效性。

例如重投影残差应说明：

\[ `\mathbf{r}`{=tex} = `\mathbf{z}`{=tex} -
`\pi`{=tex}(`\mathbf{T}`{=tex}\_{cw}`\mathbf{P}`{=tex}\_w) \]

其中，(`\mathbf{z}`{=tex}) 是观测像素，(`\pi`{=tex}(`\cdot`{=tex}))
是相机投影函数，(`\mathbf{P}`{=tex}\_w) 是世界坐标系下的三维点。

不要在残差内部隐式读取全局配置或修改地图状态。优化器负责计算，调用模块负责应用优化结果。

## 12. 并发与线程安全

如果系统使用 Tracking、LocalMapping、LoopClosing、Viewer 等并发模块：

1.  明确每个线程负责的数据和操作。
2.  共享数据必须定义访问规则。
3.  使用互斥锁保护共享状态，锁的范围应尽可能小。
4.  不要在持锁期间执行耗时的图像处理、优化或界面刷新。
5.  注意锁顺序，避免死锁。
6.  线程退出时应正确停止并 `join`。
7.  不要从算法线程直接操作 Qt 界面控件，应通过 Qt
    信号槽或线程安全的数据传递机制更新界面。

每个共享容器都应明确：谁写入、谁读取、是否允许并发访问。

## 13. 配置文件规范

所有可调参数尽量集中在 YAML
配置文件中，不要在算法代码中散落大量魔法数字。

配置参数应包含：

-   清晰的参数名称；
-   明确的单位；
-   合理的默认值；
-   合法范围或约束；
-   必要的注释。

示例：

``` yaml
Camera:
  Model: "KannalaBrandt8"
  Width: 512
  Height: 512
  FPS: 20.0

ORB:
  Features: 1000
  ScaleFactor: 1.2
  Levels: 8

IMU:
  Frequency: 200.0
  GyroNoise: 0.001
  AccNoise: 0.01
```

配置加载应集中在配置模块（例如
`Settings`）中。加载后应进行完整性和合法性检查，并向其他模块提供类型明确的参数接口。

## 14. 日志与调试规范

日志应包含模块标识，重要状态变化应有记录。

建议区分：

-   `INFO`：初始化成功、模块启动、关键流程状态；
-   `WARN`：可恢复异常、数据质量异常；
-   `ERROR`：模块初始化失败、关键数据无效、算法无法继续；
-   `DEBUG`：仅用于开发阶段的详细调试信息。

避免在高频循环中无条件输出大量日志。性能评估时应控制日志输出，避免日志本身影响运行速度。

## 15. Qt 与算法模块边界

Qt 只负责界面和交互，不应成为核心算法的依赖。

推荐数据流：

``` text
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

-   核心算法模块不得依赖 `QWidget` 等界面类型。
-   Viewer 接收可视化所需的数据快照，不直接修改核心地图。
-   跨线程更新界面使用信号槽或安全的数据队列。
-   界面刷新频率与算法运行频率可以不同。
-   界面关闭时应正确通知后台线程退出。

## 16. 注释与文档规范

注释应解释"为什么这样做"和"数学含义"，而不是重复代码本身。

适合写注释的内容：

-   坐标系定义和变换方向；
-   公式、残差和雅可比的数学含义；
-   算法选择原因；
-   参数单位和约束；
-   线程安全要求；
-   不明显的边界条件。

复杂函数可使用简短说明：

``` cpp
/**
 * @brief 将相机坐标系下的三维点投影到图像平面。
 * @param point 相机坐标系下的三维点，单位为米。
 * @return 像素坐标；若投影无效，应按接口约定返回失败状态。
 */
```

不要添加与实现不一致的注释。修改代码时应同步更新相关注释和文档。

## 17. 测试规范

新增模块应尽量提供对应测试。建议按以下层次组织：

1.  **单元测试**：验证单个类或函数的输入输出。
2.  **模块测试**：验证相机、特征、IMU 预积分、优化等模块协作。
3.  **数据集测试**：在 TUM-VI 等数据集上验证完整流程。
4.  **回归测试**：修改算法后，对比修改前后的结果，防止已有功能退化。

重点测试：

-   相机投影与反投影的一致性；
-   坐标变换正反方向；
-   IMU 预积分的时间间隔和单位；
-   配置缺失、参数越界和文件读取失败；
-   优化前后的残差变化；
-   线程退出和资源释放；
-   不同数据序列下的轨迹稳定性。

测试结果应记录配置文件、数据集序列、运行参数和评估指标，确保结果可复现。

## 18. CMake 规范

-   使用 `target_include_directories()` 管理头文件路径。
-   使用 `target_link_libraries()` 管理依赖。
-   优先使用 `find_package()` 查找系统依赖。
-   不要在多个目录重复硬编码相同依赖路径。
-   核心算法、Qt 界面和测试程序应尽量拆分为独立 target。
-   新增 `.cc` 文件后，必须同步更新对应的 CMake 源文件列表。
-   编译选项尽量按 target 设置，避免无差别影响第三方库。

示例：

``` cmake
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

## 19. Git 与提交规范

### 19.1 分支管理

建议：

-   `main`：稳定、可运行版本；
-   `dev`：日常开发集成；
-   `feature/<name>`：功能开发；
-   `fix/<name>`：问题修复。

个人小项目可根据实际情况简化分支，但应避免直接把未验证的大量改动提交到稳定分支。

### 19.2 Commit 信息

提交信息采用简洁、明确的格式：

``` text
feat: add KannalaBrandt8 camera model
fix: correct IMU timestamp conversion
refactor: separate camera model interface
test: add camera projection tests
docs: update code design specification
build: update CMake dependencies
```

### 19.3 不应提交的文件

通常不提交：

``` gitignore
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

注意：如果 `lib/`
中包含项目必须使用且由项目维护的第三方库，应根据实际情况调整忽略规则，不要机械地忽略所有库文件。

提交前至少执行：

``` bash
git status
git diff
cmake --build build -j$(nproc)
```

## 20. 新增模块的开发流程

新增一个类或模块时，建议按以下顺序执行：

1.  明确模块职责，以及它不负责的内容。
2.  确定输入、输出、坐标系、单位和数据所有权。
3.  设计头文件接口，再编写源文件实现。
4.  检查是否能复用已有类，避免重复实现。
5.  增加参数合法性检查和必要日志。
6.  编写单元测试或最小可运行示例。
7.  更新 CMake 文件。
8.  编译并运行测试。
9.  检查线程安全、资源释放和接口依赖。
10. 更新必要文档并提交 Git。

## 21. Code Review 检查清单

每次提交或合并代码前，检查以下事项：

-   [ ] 类和函数职责是否清晰？
-   [ ] 命名是否符合项目规范？
-   [ ] 头文件是否存在不必要的依赖？
-   [ ] 是否存在重复代码或过度复杂的抽象？
-   [ ] 是否明确对象所有权和生命周期？
-   [ ] 是否正确处理空数据、无效输入和边界条件？
-   [ ] 坐标系、变换方向和单位是否明确？
-   [ ] 是否存在未初始化变量或潜在越界？
-   [ ] 是否存在数据竞争、死锁或线程退出问题？
-   [ ] 是否添加或更新了测试？
-   [ ] CMake 是否包含新增源文件和依赖？
-   [ ] 是否产生了不应提交的构建产物？
-   [ ] 文档和注释是否与实际代码一致？

## 22. 规范变更原则

本规范是项目协作和长期维护的基础。需要调整规范时：

1.  先说明当前规范存在的问题；
2.  给出调整理由和影响范围；
3.  确保新规范在整个项目中保持一致；
4.  必要时分阶段迁移旧代码；
5.  更新本文档，避免规范与代码长期不一致。

**最终原则：代码首先要正确，其次要清晰，再考虑性能和抽象。不要为了形式上的统一牺牲算法正确性，也不要为了短期开发速度破坏模块边界。**

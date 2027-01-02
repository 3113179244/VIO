#include "ORBextractor.h"

#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <list>
#include <stdexcept>
#include <utility>
#include <vector>

static constexpr int kPatchSize = 31;
static constexpr int kHalfPatchSize = 15;
static constexpr int kEdgeThreshold = 19;
static constexpr int kFastBorderMargin = 3;
static constexpr int kCellSize = 30;
static constexpr int kDescriptorBytes = 32;
static constexpr int kPatternPairs = 256;
static constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;

// TODO: 替换为 ORB-SLAM3 原版 BRIEF 采样模板（256 对，共 1024 个整数）
static int bit_pattern_31_[256 * 4] =
    {
        8, -3, 9, 5 /*mean (0), correlation (0)*/,
        4, 2, 7, -12 /*mean (1.12461e-05), correlation (0.0437584)*/,
        -11, 9, -8, 2 /*mean (3.37382e-05), correlation (0.0617409)*/,
        7, -12, 12, -13 /*mean (5.62303e-05), correlation (0.0636977)*/,
        2, -13, 2, 12 /*mean (0.000134953), correlation (0.085099)*/,
        1, -7, 1, 6 /*mean (0.000528565), correlation (0.0857175)*/,
        -2, -10, -2, -4 /*mean (0.0188821), correlation (0.0985774)*/,
        -13, -13, -11, -8 /*mean (0.0363135), correlation (0.0899616)*/,
        -13, -3, -12, -9 /*mean (0.121806), correlation (0.099849)*/,
        10, 4, 11, 9 /*mean (0.122065), correlation (0.093285)*/,
        -13, -8, -8, -9 /*mean (0.162787), correlation (0.0942748)*/,
        -11, 7, -9, 12 /*mean (0.21561), correlation (0.0974438)*/,
        7, 7, 12, 6 /*mean (0.160583), correlation (0.130064)*/,
        -4, -5, -3, 0 /*mean (0.228171), correlation (0.132998)*/,
        -13, 2, -12, -3 /*mean (0.00997526), correlation (0.145926)*/,
        -9, 0, -7, 5 /*mean (0.198234), correlation (0.143636)*/,
        12, -6, 12, -1 /*mean (0.0676226), correlation (0.16689)*/,
        -3, 6, -2, 12 /*mean (0.166847), correlation (0.171682)*/,
        -6, -13, -4, -8 /*mean (0.101215), correlation (0.179716)*/,
        11, -13, 12, -8 /*mean (0.200641), correlation (0.192279)*/,
        4, 7, 5, 1 /*mean (0.205106), correlation (0.186848)*/,
        5, -3, 10, -3 /*mean (0.234908), correlation (0.192319)*/,
        3, -7, 6, 12 /*mean (0.0709964), correlation (0.210872)*/,
        -8, -7, -6, -2 /*mean (0.0939834), correlation (0.212589)*/,
        -2, 11, -1, -10 /*mean (0.127778), correlation (0.20866)*/,
        -13, 12, -8, 10 /*mean (0.14783), correlation (0.206356)*/,
        -7, 3, -5, -3 /*mean (0.182141), correlation (0.198942)*/,
        -4, 2, -3, 7 /*mean (0.188237), correlation (0.21384)*/,
        -10, -12, -6, 11 /*mean (0.14865), correlation (0.23571)*/,
        5, -12, 6, -7 /*mean (0.222312), correlation (0.23324)*/,
        5, -6, 7, -1 /*mean (0.229082), correlation (0.23389)*/,
        1, 0, 4, -5 /*mean (0.241577), correlation (0.215286)*/,
        9, 11, 11, -13 /*mean (0.00338507), correlation (0.251373)*/,
        4, 7, 4, 12 /*mean (0.131005), correlation (0.257622)*/,
        2, -1, 4, 4 /*mean (0.152755), correlation (0.255205)*/,
        -4, -12, -2, 7 /*mean (0.182771), correlation (0.244867)*/,
        -8, -5, -7, -10 /*mean (0.186898), correlation (0.23901)*/,
        4, 11, 9, 12 /*mean (0.226226), correlation (0.258255)*/,
        0, -8, 1, -13 /*mean (0.0897886), correlation (0.274827)*/,
        -13, -2, -8, 2 /*mean (0.148774), correlation (0.28065)*/,
        -3, -2, -2, 3 /*mean (0.153048), correlation (0.283063)*/,
        -6, 9, -4, -9 /*mean (0.169523), correlation (0.278248)*/,
        8, 12, 10, 7 /*mean (0.225337), correlation (0.282851)*/,
        0, 9, 1, 3 /*mean (0.226687), correlation (0.278734)*/,
        7, -5, 11, -10 /*mean (0.00693882), correlation (0.305161)*/,
        -13, -6, -11, 0 /*mean (0.0227283), correlation (0.300181)*/,
        10, 7, 12, 1 /*mean (0.125517), correlation (0.31089)*/,
        -6, -3, -6, 12 /*mean (0.131748), correlation (0.312779)*/,
        10, -9, 12, -4 /*mean (0.144827), correlation (0.292797)*/,
        -13, 8, -8, -12 /*mean (0.149202), correlation (0.308918)*/,
        -13, 0, -8, -4 /*mean (0.160909), correlation (0.310013)*/,
        3, 3, 7, 8 /*mean (0.177755), correlation (0.309394)*/,
        5, 7, 10, -7 /*mean (0.212337), correlation (0.310315)*/,
        -1, 7, 1, -12 /*mean (0.214429), correlation (0.311933)*/,
        3, -10, 5, 6 /*mean (0.235807), correlation (0.313104)*/,
        2, -4, 3, -10 /*mean (0.00494827), correlation (0.344948)*/,
        -13, 0, -13, 5 /*mean (0.0549145), correlation (0.344675)*/,
        -13, -7, -12, 12 /*mean (0.103385), correlation (0.342715)*/,
        -13, 3, -11, 8 /*mean (0.134222), correlation (0.322922)*/,
        -7, 12, -4, 7 /*mean (0.153284), correlation (0.337061)*/,
        6, -10, 12, 8 /*mean (0.154881), correlation (0.329257)*/,
        -9, -1, -7, -6 /*mean (0.200967), correlation (0.33312)*/,
        -2, -5, 0, 12 /*mean (0.201518), correlation (0.340635)*/,
        -12, 5, -7, 5 /*mean (0.207805), correlation (0.335631)*/,
        3, -10, 8, -13 /*mean (0.224438), correlation (0.34504)*/,
        -7, -7, -4, 5 /*mean (0.239361), correlation (0.338053)*/,
        -3, -2, -1, -7 /*mean (0.240744), correlation (0.344322)*/,
        2, 9, 5, -11 /*mean (0.242949), correlation (0.34145)*/,
        -11, -13, -5, -13 /*mean (0.244028), correlation (0.336861)*/,
        -1, 6, 0, -1 /*mean (0.247571), correlation (0.343684)*/,
        5, -3, 5, 2 /*mean (0.000697256), correlation (0.357265)*/,
        -4, -13, -4, 12 /*mean (0.00213675), correlation (0.373827)*/,
        -9, -6, -9, 6 /*mean (0.0126856), correlation (0.373938)*/,
        -12, -10, -8, -4 /*mean (0.0152497), correlation (0.364237)*/,
        10, 2, 12, -3 /*mean (0.0299933), correlation (0.345292)*/,
        7, 12, 12, 12 /*mean (0.0307242), correlation (0.366299)*/,
        -7, -13, -6, 5 /*mean (0.0534975), correlation (0.368357)*/,
        -4, 9, -3, 4 /*mean (0.099865), correlation (0.372276)*/,
        7, -1, 12, 2 /*mean (0.117083), correlation (0.364529)*/,
        -7, 6, -5, 1 /*mean (0.126125), correlation (0.369606)*/,
        -13, 11, -12, 5 /*mean (0.130364), correlation (0.358502)*/,
        -3, 7, -2, -6 /*mean (0.131691), correlation (0.375531)*/,
        7, -8, 12, -7 /*mean (0.160166), correlation (0.379508)*/,
        -13, -7, -11, -12 /*mean (0.167848), correlation (0.353343)*/,
        1, -3, 12, 12 /*mean (0.183378), correlation (0.371916)*/,
        2, -6, 3, 0 /*mean (0.228711), correlation (0.371761)*/,
        -4, 3, -2, -13 /*mean (0.247211), correlation (0.364063)*/,
        -1, -13, 1, 9 /*mean (0.249325), correlation (0.378139)*/,
        7, 1, 8, -6 /*mean (0.000652272), correlation (0.411682)*/,
        1, -1, 3, 12 /*mean (0.00248538), correlation (0.392988)*/,
        9, 1, 12, 6 /*mean (0.0206815), correlation (0.386106)*/,
        -1, -9, -1, 3 /*mean (0.0364485), correlation (0.410752)*/,
        -13, -13, -10, 5 /*mean (0.0376068), correlation (0.398374)*/,
        7, 7, 10, 12 /*mean (0.0424202), correlation (0.405663)*/,
        12, -5, 12, 9 /*mean (0.0942645), correlation (0.410422)*/,
        6, 3, 7, 11 /*mean (0.1074), correlation (0.413224)*/,
        5, -13, 6, 10 /*mean (0.109256), correlation (0.408646)*/,
        2, -12, 2, 3 /*mean (0.131691), correlation (0.416076)*/,
        3, 8, 4, -6 /*mean (0.165081), correlation (0.417569)*/,
        2, 6, 12, -13 /*mean (0.171874), correlation (0.408471)*/,
        9, -12, 10, 3 /*mean (0.175146), correlation (0.41296)*/,
        -8, 4, -7, 9 /*mean (0.183682), correlation (0.402956)*/,
        -11, 12, -4, -6 /*mean (0.184672), correlation (0.416125)*/,
        1, 12, 2, -8 /*mean (0.191487), correlation (0.386696)*/,
        6, -9, 7, -4 /*mean (0.192668), correlation (0.394771)*/,
        2, 3, 3, -2 /*mean (0.200157), correlation (0.408303)*/,
        6, 3, 11, 0 /*mean (0.204588), correlation (0.411762)*/,
        3, -3, 8, -8 /*mean (0.205904), correlation (0.416294)*/,
        7, 8, 9, 3 /*mean (0.213237), correlation (0.409306)*/,
        -11, -5, -6, -4 /*mean (0.243444), correlation (0.395069)*/,
        -10, 11, -5, 10 /*mean (0.247672), correlation (0.413392)*/,
        -5, -8, -3, 12 /*mean (0.24774), correlation (0.411416)*/,
        -10, 5, -9, 0 /*mean (0.00213675), correlation (0.454003)*/,
        8, -1, 12, -6 /*mean (0.0293635), correlation (0.455368)*/,
        4, -6, 6, -11 /*mean (0.0404971), correlation (0.457393)*/,
        -10, 12, -8, 7 /*mean (0.0481107), correlation (0.448364)*/,
        4, -2, 6, 7 /*mean (0.050641), correlation (0.455019)*/,
        -2, 0, -2, 12 /*mean (0.0525978), correlation (0.44338)*/,
        -5, -8, -5, 2 /*mean (0.0629667), correlation (0.457096)*/,
        7, -6, 10, 12 /*mean (0.0653846), correlation (0.445623)*/,
        -9, -13, -8, -8 /*mean (0.0858749), correlation (0.449789)*/,
        -5, -13, -5, -2 /*mean (0.122402), correlation (0.450201)*/,
        8, -8, 9, -13 /*mean (0.125416), correlation (0.453224)*/,
        -9, -11, -9, 0 /*mean (0.130128), correlation (0.458724)*/,
        1, -8, 1, -2 /*mean (0.132467), correlation (0.440133)*/,
        7, -4, 9, 1 /*mean (0.132692), correlation (0.454)*/,
        -2, 1, -1, -4 /*mean (0.135695), correlation (0.455739)*/,
        11, -6, 12, -11 /*mean (0.142904), correlation (0.446114)*/,
        -12, -9, -6, 4 /*mean (0.146165), correlation (0.451473)*/,
        3, 7, 7, 12 /*mean (0.147627), correlation (0.456643)*/,
        5, 5, 10, 8 /*mean (0.152901), correlation (0.455036)*/,
        0, -4, 2, 8 /*mean (0.167083), correlation (0.459315)*/,
        -9, 12, -5, -13 /*mean (0.173234), correlation (0.454706)*/,
        0, 7, 2, 12 /*mean (0.18312), correlation (0.433855)*/,
        -1, 2, 1, 7 /*mean (0.185504), correlation (0.443838)*/,
        5, 11, 7, -9 /*mean (0.185706), correlation (0.451123)*/,
        3, 5, 6, -8 /*mean (0.188968), correlation (0.455808)*/,
        -13, -4, -8, 9 /*mean (0.191667), correlation (0.459128)*/,
        -5, 9, -3, -3 /*mean (0.193196), correlation (0.458364)*/,
        -4, -7, -3, -12 /*mean (0.196536), correlation (0.455782)*/,
        6, 5, 8, 0 /*mean (0.1972), correlation (0.450481)*/,
        -7, 6, -6, 12 /*mean (0.199438), correlation (0.458156)*/,
        -13, 6, -5, -2 /*mean (0.211224), correlation (0.449548)*/,
        1, -10, 3, 10 /*mean (0.211718), correlation (0.440606)*/,
        4, 1, 8, -4 /*mean (0.213034), correlation (0.443177)*/,
        -2, -2, 2, -13 /*mean (0.234334), correlation (0.455304)*/,
        2, -12, 12, 12 /*mean (0.235684), correlation (0.443436)*/,
        -2, -13, 0, -6 /*mean (0.237674), correlation (0.452525)*/,
        4, 1, 9, 3 /*mean (0.23962), correlation (0.444824)*/,
        -6, -10, -3, -5 /*mean (0.248459), correlation (0.439621)*/,
        -3, -13, -1, 1 /*mean (0.249505), correlation (0.456666)*/,
        7, 5, 12, -11 /*mean (0.00119208), correlation (0.495466)*/,
        4, -2, 5, -7 /*mean (0.00372245), correlation (0.484214)*/,
        -13, 9, -9, -5 /*mean (0.00741116), correlation (0.499854)*/,
        7, 1, 8, 6 /*mean (0.0208952), correlation (0.499773)*/,
        7, -8, 7, 6 /*mean (0.0220085), correlation (0.501609)*/,
        -7, -4, -7, 1 /*mean (0.0233806), correlation (0.496568)*/,
        -8, 11, -7, -8 /*mean (0.0236505), correlation (0.489719)*/,
        -13, 6, -12, -8 /*mean (0.0268781), correlation (0.503487)*/,
        2, 4, 3, 9 /*mean (0.0323324), correlation (0.501938)*/,
        10, -5, 12, 3 /*mean (0.0399235), correlation (0.494029)*/,
        -6, -5, -6, 7 /*mean (0.0420153), correlation (0.486579)*/,
        8, -3, 9, -8 /*mean (0.0548021), correlation (0.484237)*/,
        2, -12, 2, 8 /*mean (0.0616622), correlation (0.496642)*/,
        -11, -2, -10, 3 /*mean (0.0627755), correlation (0.498563)*/,
        -12, -13, -7, -9 /*mean (0.0829622), correlation (0.495491)*/,
        -11, 0, -10, -5 /*mean (0.0843342), correlation (0.487146)*/,
        5, -3, 11, 8 /*mean (0.0929937), correlation (0.502315)*/,
        -2, -13, -1, 12 /*mean (0.113327), correlation (0.48941)*/,
        -1, -8, 0, 9 /*mean (0.132119), correlation (0.467268)*/,
        -13, -11, -12, -5 /*mean (0.136269), correlation (0.498771)*/,
        -10, -2, -10, 11 /*mean (0.142173), correlation (0.498714)*/,
        -3, 9, -2, -13 /*mean (0.144141), correlation (0.491973)*/,
        2, -3, 3, 2 /*mean (0.14892), correlation (0.500782)*/,
        -9, -13, -4, 0 /*mean (0.150371), correlation (0.498211)*/,
        -4, 6, -3, -10 /*mean (0.152159), correlation (0.495547)*/,
        -4, 12, -2, -7 /*mean (0.156152), correlation (0.496925)*/,
        -6, -11, -4, 9 /*mean (0.15749), correlation (0.499222)*/,
        6, -3, 6, 11 /*mean (0.159211), correlation (0.503821)*/,
        -13, 11, -5, 5 /*mean (0.162427), correlation (0.501907)*/,
        11, 11, 12, 6 /*mean (0.16652), correlation (0.497632)*/,
        7, -5, 12, -2 /*mean (0.169141), correlation (0.484474)*/,
        -1, 12, 0, 7 /*mean (0.169456), correlation (0.495339)*/,
        -4, -8, -3, -2 /*mean (0.171457), correlation (0.487251)*/,
        -7, 1, -6, 7 /*mean (0.175), correlation (0.500024)*/,
        -13, -12, -8, -13 /*mean (0.175866), correlation (0.497523)*/,
        -7, -2, -6, -8 /*mean (0.178273), correlation (0.501854)*/,
        -8, 5, -6, -9 /*mean (0.181107), correlation (0.494888)*/,
        -5, -1, -4, 5 /*mean (0.190227), correlation (0.482557)*/,
        -13, 7, -8, 10 /*mean (0.196739), correlation (0.496503)*/,
        1, 5, 5, -13 /*mean (0.19973), correlation (0.499759)*/,
        1, 0, 10, -13 /*mean (0.204465), correlation (0.49873)*/,
        9, 12, 10, -1 /*mean (0.209334), correlation (0.49063)*/,
        5, -8, 10, -9 /*mean (0.211134), correlation (0.503011)*/,
        -1, 11, 1, -13 /*mean (0.212), correlation (0.499414)*/,
        -9, -3, -6, 2 /*mean (0.212168), correlation (0.480739)*/,
        -1, -10, 1, 12 /*mean (0.212731), correlation (0.502523)*/,
        -13, 1, -8, -10 /*mean (0.21327), correlation (0.489786)*/,
        8, -11, 10, -6 /*mean (0.214159), correlation (0.488246)*/,
        2, -13, 3, -6 /*mean (0.216993), correlation (0.50287)*/,
        7, -13, 12, -9 /*mean (0.223639), correlation (0.470502)*/,
        -10, -10, -5, -7 /*mean (0.224089), correlation (0.500852)*/,
        -10, -8, -8, -13 /*mean (0.228666), correlation (0.502629)*/,
        4, -6, 8, 5 /*mean (0.22906), correlation (0.498305)*/,
        3, 12, 8, -13 /*mean (0.233378), correlation (0.503825)*/,
        -4, 2, -3, -3 /*mean (0.234323), correlation (0.476692)*/,
        5, -13, 10, -12 /*mean (0.236392), correlation (0.475462)*/,
        4, -13, 5, -1 /*mean (0.236842), correlation (0.504132)*/,
        -9, 9, -4, 3 /*mean (0.236977), correlation (0.497739)*/,
        0, 3, 3, -9 /*mean (0.24314), correlation (0.499398)*/,
        -12, 1, -6, 1 /*mean (0.243297), correlation (0.489447)*/,
        3, 2, 4, -8 /*mean (0.00155196), correlation (0.553496)*/,
        -10, -10, -10, 9 /*mean (0.00239541), correlation (0.54297)*/,
        8, -13, 12, 12 /*mean (0.0034413), correlation (0.544361)*/,
        -8, -12, -6, -5 /*mean (0.003565), correlation (0.551225)*/,
        2, 2, 3, 7 /*mean (0.00835583), correlation (0.55285)*/,
        10, 6, 11, -8 /*mean (0.00885065), correlation (0.540913)*/,
        6, 8, 8, -12 /*mean (0.0101552), correlation (0.551085)*/,
        -7, 10, -6, 5 /*mean (0.0102227), correlation (0.533635)*/,
        -3, -9, -3, 9 /*mean (0.0110211), correlation (0.543121)*/,
        -1, -13, -1, 5 /*mean (0.0113473), correlation (0.550173)*/,
        -3, -7, -3, 4 /*mean (0.0140913), correlation (0.554774)*/,
        -8, -2, -8, 3 /*mean (0.017049), correlation (0.55461)*/,
        4, 2, 12, 12 /*mean (0.01778), correlation (0.546921)*/,
        2, -5, 3, 11 /*mean (0.0224022), correlation (0.549667)*/,
        6, -9, 11, -13 /*mean (0.029161), correlation (0.546295)*/,
        3, -1, 7, 12 /*mean (0.0303081), correlation (0.548599)*/,
        11, -1, 12, 4 /*mean (0.0355151), correlation (0.523943)*/,
        -3, 0, -3, 6 /*mean (0.0417904), correlation (0.543395)*/,
        4, -11, 4, 12 /*mean (0.0487292), correlation (0.542818)*/,
        2, -4, 2, 1 /*mean (0.0575124), correlation (0.554888)*/,
        -10, -6, -8, 1 /*mean (0.0594242), correlation (0.544026)*/,
        -13, 7, -11, 1 /*mean (0.0597391), correlation (0.550524)*/,
        -13, 12, -11, -13 /*mean (0.0608974), correlation (0.55383)*/,
        6, 0, 11, -13 /*mean (0.065126), correlation (0.552006)*/,
        0, -1, 1, 4 /*mean (0.074224), correlation (0.546372)*/,
        -13, 3, -9, -2 /*mean (0.0808592), correlation (0.554875)*/,
        -9, 8, -6, -3 /*mean (0.0883378), correlation (0.551178)*/,
        -13, -6, -8, -2 /*mean (0.0901035), correlation (0.548446)*/,
        5, -9, 8, 10 /*mean (0.0949843), correlation (0.554694)*/,
        2, 7, 3, -9 /*mean (0.0994152), correlation (0.550979)*/,
        -1, -6, -1, -1 /*mean (0.10045), correlation (0.552714)*/,
        9, 5, 11, -2 /*mean (0.100686), correlation (0.552594)*/,
        11, -3, 12, -8 /*mean (0.101091), correlation (0.532394)*/,
        3, 0, 3, 5 /*mean (0.101147), correlation (0.525576)*/,
        -1, 4, 0, 10 /*mean (0.105263), correlation (0.531498)*/,
        3, -6, 4, 5 /*mean (0.110785), correlation (0.540491)*/,
        -13, 0, -10, 5 /*mean (0.112798), correlation (0.536582)*/,
        5, 8, 12, 11 /*mean (0.114181), correlation (0.555793)*/,
        8, 9, 9, -6 /*mean (0.117431), correlation (0.553763)*/,
        7, -4, 8, -12 /*mean (0.118522), correlation (0.553452)*/,
        -10, 4, -10, 9 /*mean (0.12094), correlation (0.554785)*/,
        7, 3, 12, 4 /*mean (0.122582), correlation (0.555825)*/,
        9, -7, 10, -2 /*mean (0.124978), correlation (0.549846)*/,
        7, 0, 12, -2 /*mean (0.127002), correlation (0.537452)*/,
        -1, -6, 0, -11 /*mean (0.127148), correlation (0.547401)*/
};

/**
 * @brief 四叉树划分节点，保存当前矩形像素域及落入其中的候选关键点。
 */
struct ExtractorNode
{
    /**
     * @brief 将当前节点均分为四个象限子节点，并按像素坐标分配候选关键点。
     * @param n1 左上象限输出节点。
     * @param n2 右上象限输出节点。
     * @param n3 左下象限输出节点。
     * @param n4 右下象限输出节点。
     */
    void DivideNode(ExtractorNode &n1,
                    ExtractorNode &n2,
                    ExtractorNode &n3,
                    ExtractorNode &n4) const;

    std::vector<cv::KeyPoint> mvKeys;
    cv::Point2i mUL{0, 0};
    cv::Point2i mUR{0, 0};
    cv::Point2i mBL{0, 0};
    cv::Point2i mBR{0, 0};
    std::list<ExtractorNode>::iterator mLit;
    bool mbNoMore = false;
};

/**
 * @brief 将当前四叉树节点均分为四个象限子节点，并按像素坐标分配候选关键点。
 * @param node 待划分的父节点。
 * @param n1 左上象限输出节点。
 * @param n2 右上象限输出节点。
 * @param n3 左下象限输出节点。
 * @param n4 右下象限输出节点。
 */
static void DivideNode(const ExtractorNode& node,
                       ExtractorNode& n1,
                       ExtractorNode& n2,
                       ExtractorNode& n3,
                       ExtractorNode& n4)
{
    const int halfX = (node.mUR.x - node.mUL.x) / 2;
    const int halfY = (node.mBR.y - node.mUL.y) / 2;

    n1.mUL = node.mUL;
    n1.mUR = cv::Point2i(node.mUL.x + halfX, node.mUL.y);
    n1.mBL = cv::Point2i(node.mUL.x, node.mUL.y + halfY);
    n1.mBR = cv::Point2i(node.mUL.x + halfX, node.mUL.y + halfY);
    n1.mvKeys.reserve(node.mvKeys.size());

    n2.mUL = n1.mUR;
    n2.mUR = node.mUR;
    n2.mBL = n1.mBR;
    n2.mBR = cv::Point2i(node.mUR.x, node.mUL.y + halfY);
    n2.mvKeys.reserve(node.mvKeys.size());

    n3.mUL = n1.mBL;
    n3.mUR = n1.mBR;
    n3.mBL = node.mBL;
    n3.mBR = cv::Point2i(n1.mBR.x, node.mBL.y);
    n3.mvKeys.reserve(node.mvKeys.size());

    n4.mUL = n3.mUR;
    n4.mUR = n2.mBR;
    n4.mBL = n3.mBR;
    n4.mBR = node.mBR;
    n4.mvKeys.reserve(node.mvKeys.size());

    for (const cv::KeyPoint& kp : node.mvKeys)
    {
        if (kp.pt.x < static_cast<float>(n1.mUR.x))
        {
            if (kp.pt.y < static_cast<float>(n1.mBR.y))
                n1.mvKeys.push_back(kp);
            else
                n3.mvKeys.push_back(kp);
        }
        else if (kp.pt.y < static_cast<float>(n1.mBR.y))
        {
            n2.mvKeys.push_back(kp);
        }
        else
        {
            n4.mvKeys.push_back(kp);
        }
    }

    auto markIfLeaf = [](ExtractorNode& child)
    {
        if (child.mvKeys.size() == 1 ||
            (child.mUR.x - child.mUL.x <= 1 && child.mBR.y - child.mUL.y <= 1))
        {
            child.mbNoMore = true;
        }
    };

    markIfLeaf(n1);
    markIfLeaf(n2);
    markIfLeaf(n3);
    markIfLeaf(n4);
}

/**
 * @brief 使用灰度质心法计算关键点主方向（IC_Angle）。
 * @param image 对应金字塔层单通道灰度图（CV_8UC1）。
 * @param point 关键点像素坐标（pixel，需保证距图像边界 >= kHalfPatchSize）。
 * @param uMax 半径 kHalfPatchSize 圆域各行水平半宽查找表。
 * @return 主方向角度，单位为度，范围 [0, 360)。
 */
static float ComputeOrientationAngle(const cv::Mat &image,
                                     const cv::Point2f &point,
                                     const std::vector<int> &uMax)
{
    int m01 = 0;
    int m10 = 0;

    const uchar *center = &image.at<uchar>(cvRound(point.y), cvRound(point.x));
    const std::ptrdiff_t step = static_cast<std::ptrdiff_t>(image.step1());

    // 中心行 v = 0，仅贡献 x 方向一阶矩
    for (int u = -kHalfPatchSize; u <= kHalfPatchSize; ++u)
        m10 += u * static_cast<int>(center[u]);

    // 利用圆域上下对称性合并 v 与 -v 两行
    for (int v = 1; v <= kHalfPatchSize; ++v)
    {
        int vSum = 0;
        const int d = uMax[static_cast<std::size_t>(v)];
        for (int u = -d; u <= d; ++u)
        {
            const int valPlus = static_cast<int>(center[static_cast<std::ptrdiff_t>(v) * step + u]);
            const int valMinus = static_cast<int>(center[-static_cast<std::ptrdiff_t>(v) * step + u]);
            vSum += (valPlus - valMinus);
            m10 += u * (valPlus + valMinus);
        }
        m01 += v * vSum;
    }

    float angle = cv::fastAtan2(static_cast<float>(m01), static_cast<float>(m10));
    if (angle >= 360.0f)
        angle -= 360.0f;

    return angle;
}

/**
 * @brief 计算单个关键点的 32 字节旋转 BRIEF 描述子（与 ORB-SLAM3 / OpenCV 位序一致）。
 * @param keypoint 当前层关键点（需已填充有效 angle，单位为度）。
 * @param image 经过 7x7 高斯模糊的当前层灰度图（CV_8UC1）。
 * @param pattern 指向 512 个采样点（256 对）的首指针。
 * @param desc 输出 32 字节描述子缓冲区首地址。
 */
static void ComputeOrbDescriptor(const cv::KeyPoint &keypoint,
                                 const cv::Mat &image,
                                 const cv::Point *pattern,
                                 uchar *desc)
{
    const float angleRad = keypoint.angle * kDegToRad;
    const float cosAngle = std::cos(angleRad);
    const float sinAngle = std::sin(angleRad);

    const uchar *center = &image.at<uchar>(cvRound(keypoint.pt.y), cvRound(keypoint.pt.x));
    const std::ptrdiff_t step = static_cast<std::ptrdiff_t>(image.step1());

    auto sampleValue = [center, step, cosAngle, sinAngle](const cv::Point &pt) -> uchar
    {
        const float px = static_cast<float>(pt.x);
        const float py = static_cast<float>(pt.y);
        const int dx = cvRound(px * cosAngle - py * sinAngle);
        const int dy = cvRound(px * sinAngle + py * cosAngle);
        return center[static_cast<std::ptrdiff_t>(dy) * step + static_cast<std::ptrdiff_t>(dx)];
    };

    for (int i = 0; i < kDescriptorBytes; ++i, pattern += 16)
    {
        int byteVal = 0;
        for (int bit = 0; bit < 8; ++bit)
        {
            const uchar t0 = sampleValue(pattern[2 * bit]);
            const uchar t1 = sampleValue(pattern[2 * bit + 1]);
            if (t0 < t1)
                byteVal |= (1 << bit);
        }
        desc[i] = static_cast<uchar>(byteVal);
    }
}

/**
 * @brief 批量计算同一金字塔层内所有关键点的 ORB 描述子。
 * @param image 经过高斯模糊的当前层灰度图（CV_8UC1）。
 * @param keypoints 当前层关键点列表。
 * @param descriptors 输出描述子矩阵（行数 >= keypoints.size()，列数为 32，类型为 CV_8U）。
 * @param pattern BRIEF 采样点列表（长度 512）。
 */
static void ComputeDescriptors(const cv::Mat &image,
                               const std::vector<cv::KeyPoint> &keypoints,
                               cv::Mat &descriptors,
                               const std::vector<cv::Point> &pattern)
{
    const cv::Point *patternData = pattern.data();
    for (std::size_t i = 0; i < keypoints.size(); ++i)
    {
        ComputeOrbDescriptor(
            keypoints[i],
            image,
            patternData,
            descriptors.ptr<uchar>(static_cast<int>(i)));
    }
}

ORBextractor::ORBextractor(int nFeatures,
                           float scaleFactor,
                           int nLevels,
                           int iniThFast,
                           int minThFast)
    : mnFeatures(nFeatures),
      mfScaleFactor(scaleFactor),
      mnLevels(nLevels),
      mnIniThFast(iniThFast),
      mnMinThFast(minThFast)
{
    if (mnFeatures <= 0)
    {
        throw std::invalid_argument(
            "[ERROR][ORBextractor] nFeatures must be positive.");
    }

    if (!std::isfinite(mfScaleFactor) || mfScaleFactor <= 1.0f)
    {
        throw std::invalid_argument(
            "[ERROR][ORBextractor] scaleFactor must be finite and greater than 1.0.");
    }

    if (mnLevels < 1)
    {
        throw std::invalid_argument(
            "[ERROR][ORBextractor] nLevels must be at least 1.");
    }

    if (mnIniThFast < 0 || mnIniThFast > 255)
    {
        throw std::invalid_argument(
            "[ERROR][ORBextractor] iniThFast must be in [0, 255].");
    }

    if (mnMinThFast < 0 || mnMinThFast > mnIniThFast)
    {
        throw std::invalid_argument(
            "[ERROR][ORBextractor] minThFast must be in [0, iniThFast].");
    }

    const std::size_t levelCount = static_cast<std::size_t>(mnLevels);
    mvScaleFactor.resize(levelCount);
    mvInvScaleFactor.resize(levelCount);
    mvLevelSigma2.resize(levelCount);
    mvInvLevelSigma2.resize(levelCount);
    mvImagePyramid.resize(levelCount);

    mvScaleFactor[0] = 1.0f;
    mvLevelSigma2[0] = 1.0f;
    for (int level = 1; level < mnLevels; ++level)
    {
        const std::size_t idx = static_cast<std::size_t>(level);
        mvScaleFactor[idx] = mvScaleFactor[idx - 1] * mfScaleFactor;
        mvLevelSigma2[idx] = mvScaleFactor[idx] * mvScaleFactor[idx];

        if (!std::isfinite(mvScaleFactor[idx]) || !std::isfinite(mvLevelSigma2[idx]))
        {
            throw std::invalid_argument(
                "[ERROR][ORBextractor] Pyramid scale factor overflowed for the given nLevels.");
        }
    }

    for (std::size_t idx = 0; idx < levelCount; ++idx)
    {
        mvInvScaleFactor[idx] = 1.0f / mvScaleFactor[idx];
        mvInvLevelSigma2[idx] = 1.0f / mvLevelSigma2[idx];

        if (!std::isfinite(mvInvScaleFactor[idx]) || mvInvScaleFactor[idx] <= 0.0f ||
            !std::isfinite(mvInvLevelSigma2[idx]) || mvInvLevelSigma2[idx] <= 0.0f)
        {
            throw std::invalid_argument(
                "[ERROR][ORBextractor] Inverse pyramid scale factor underflowed or is invalid.");
        }
    }

    // 按几何级数分配各金字塔层特征点预算，使面积越大的底层获得越多特征
    mvFeaturesPerLevel.resize(levelCount);
    const double factor = 1.0 / static_cast<double>(mfScaleFactor);
    const double denominator = 1.0 - std::pow(factor, static_cast<double>(mnLevels));
    double desiredFeaturesPerScale =
        (mnLevels == 1 || denominator <= 0.0)
            ? (static_cast<double>(mnFeatures) / static_cast<double>(mnLevels))
            : (static_cast<double>(mnFeatures) * (1.0 - factor) / denominator);

    int sumFeatures = 0;
    for (int level = 0; level < mnLevels - 1; ++level)
    {
        const std::size_t idx = static_cast<std::size_t>(level);
        mvFeaturesPerLevel[idx] = cvRound(desiredFeaturesPerScale);
        sumFeatures += mvFeaturesPerLevel[idx];
        desiredFeaturesPerScale *= factor;
    }
    mvFeaturesPerLevel[levelCount - 1] = std::max(mnFeatures - sumFeatures, 0);

    // 拷贝 256 对（512 个）BRIEF 采样偏移点
    mvPattern.reserve(static_cast<std::size_t>(kPatternPairs * 2));
    for (int i = 0; i < kPatternPairs * 2; ++i)
    {
        const std::size_t base = static_cast<std::size_t>(2 * i);
        mvPattern.emplace_back(bit_pattern_31_[base], bit_pattern_31_[base + 1]);
    }

    // 预计算灰度质心圆域（半径 kHalfPatchSize）各行水平半宽，利用 1/8 圆周对称补全
    mvUmax.resize(static_cast<std::size_t>(kHalfPatchSize + 1));
    const double halfDiag = static_cast<double>(kHalfPatchSize) * std::sqrt(2.0) / 2.0;
    const int vmax = cvFloor(halfDiag + 1.0);
    const int vmin = cvCeil(halfDiag);
    const double hp2 = static_cast<double>(kHalfPatchSize * kHalfPatchSize);

    for (int v = 0; v <= vmax; ++v)
    {
        mvUmax[static_cast<std::size_t>(v)] =
            cvRound(std::sqrt(hp2 - static_cast<double>(v * v)));
    }

    int v0 = 0;
    for (int v = kHalfPatchSize; v >= vmin; --v)
    {
        while (mvUmax[static_cast<std::size_t>(v0)] == mvUmax[static_cast<std::size_t>(v0 + 1)])
            ++v0;
        mvUmax[static_cast<std::size_t>(v)] = v0;
        ++v0;
    }
}

int ORBextractor::operator()(const cv::Mat &image,
                             const cv::Mat &mask,
                             std::vector<cv::KeyPoint> &keypoints,
                             cv::Mat &descriptors,
                             const std::vector<int> &lappingArea)
{
    keypoints.clear();
    descriptors.release();

    if (image.empty() || image.type() != CV_8UC1)
    {
        std::cerr << "[ERROR][ORBextractor] Input image must be non-empty CV_8UC1." << std::endl;
        return -1;
    }

    if (!mask.empty() && (mask.size() != image.size() || mask.type() != CV_8UC1))
    {
        std::cerr << "[ERROR][ORBextractor] Mask must match image size and be CV_8UC1."
                  << std::endl;
        return -1;
    }

    const bool hasLappingArea = !lappingArea.empty();
    if (hasLappingArea)
    {
        if (lappingArea.size() != 2 ||
            lappingArea[0] < 0 ||
            lappingArea[0] > lappingArea[1] ||
            lappingArea[1] >= image.cols)
        {
            std::cerr << "[ERROR][ORBextractor] Invalid lappingArea interval; "
                      << "expected [begin, end] within [0, " << image.cols - 1 << "]."
                      << std::endl;
            return -1;
        }
    }

    ComputePyramid(image);

    std::vector<std::vector<cv::KeyPoint>> allKeypoints;
    ComputeKeyPointsOctTree(mask, allKeypoints);

    int totalKeypoints = 0;
    for (int level = 0; level < mnLevels; ++level)
        totalKeypoints += static_cast<int>(allKeypoints[static_cast<std::size_t>(level)].size());

    if (totalKeypoints == 0)
        return 0;

    cv::Mat rawDescriptors(totalKeypoints, kDescriptorBytes, CV_8U);
    std::vector<cv::KeyPoint> rawKeypoints;
    rawKeypoints.reserve(static_cast<std::size_t>(totalKeypoints));

    int offset = 0;
    for (int level = 0; level < mnLevels; ++level)
    {
        const std::size_t idx = static_cast<std::size_t>(level);
        std::vector<cv::KeyPoint> &levelKeys = allKeypoints[idx];
        const int levelKeyCount = static_cast<int>(levelKeys.size());
        if (levelKeyCount == 0)
            continue;

        // 仅在模糊副本上计算描述子，保持 mvImagePyramid 内部图像为原始未模糊视图
        cv::Mat blurred;
        cv::GaussianBlur(
            mvImagePyramid[idx],
            blurred,
            cv::Size(7, 7),
            2.0,
            2.0,
            cv::BORDER_REFLECT_101);

        cv::Mat levelDesc = rawDescriptors.rowRange(offset, offset + levelKeyCount);
        ComputeDescriptors(blurred, levelKeys, levelDesc, mvPattern);
        offset += levelKeyCount;

        // 将关键点坐标还原至第 0 层像素坐标系
        if (level != 0)
        {
            const float scale = mvScaleFactor[idx];
            for (cv::KeyPoint &kp : levelKeys)
                kp.pt *= scale;
        }

        rawKeypoints.insert(rawKeypoints.end(), levelKeys.begin(), levelKeys.end());
    }

    if (!hasLappingArea)
    {
        keypoints = std::move(rawKeypoints);
        descriptors = std::move(rawDescriptors);
        return totalKeypoints;
    }

    // 双目重叠区分区：[0, monoIndex) 位于重叠区外，[monoIndex, N) 位于闭区间 [begin, end] 内
    const float lapBegin = static_cast<float>(lappingArea[0]);
    const float lapEnd = static_cast<float>(lappingArea[1]);

    keypoints.reserve(static_cast<std::size_t>(totalKeypoints));
    cv::Mat reorderedDescriptors(totalKeypoints, kDescriptorBytes, CV_8U);

    int writeRow = 0;
    for (int i = 0; i < totalKeypoints; ++i)
    {
        const cv::KeyPoint &kp = rawKeypoints[static_cast<std::size_t>(i)];
        if (kp.pt.x >= lapBegin && kp.pt.x <= lapEnd)
            continue;

        keypoints.push_back(kp);
        rawDescriptors.row(i).copyTo(reorderedDescriptors.row(writeRow));
        ++writeRow;
    }

    const int monoIndex = writeRow;
    for (int i = 0; i < totalKeypoints; ++i)
    {
        const cv::KeyPoint &kp = rawKeypoints[static_cast<std::size_t>(i)];
        if (kp.pt.x < lapBegin || kp.pt.x > lapEnd)
            continue;

        keypoints.push_back(kp);
        rawDescriptors.row(i).copyTo(reorderedDescriptors.row(writeRow));
        ++writeRow;
    }

    descriptors = std::move(reorderedDescriptors);
    return monoIndex;
}

void ORBextractor::ComputePyramid(const cv::Mat &image)
{
    for (int level = 0; level < mnLevels; ++level)
    {
        const std::size_t idx = static_cast<std::size_t>(level);
        const float invScale = mvInvScaleFactor[idx];
        const int scaledWidth = std::max(1, cvRound(static_cast<float>(image.cols) * invScale));
        const int scaledHeight = std::max(1, cvRound(static_cast<float>(image.rows) * invScale));

        const cv::Size logicalSize(scaledWidth, scaledHeight);
        const cv::Size wholeSize(scaledWidth + kEdgeThreshold * 2,
                                 scaledHeight + kEdgeThreshold * 2);

        cv::Mat temp(wholeSize, image.type());
        mvImagePyramid[idx] = temp(
            cv::Rect(kEdgeThreshold, kEdgeThreshold, scaledWidth, scaledHeight));

        if (level == 0)
        {
            cv::copyMakeBorder(
                image,
                temp,
                kEdgeThreshold,
                kEdgeThreshold,
                kEdgeThreshold,
                kEdgeThreshold,
                cv::BORDER_REFLECT_101);
        }
        else
        {
            cv::Mat resized;
            cv::resize(mvImagePyramid[idx - 1], resized, logicalSize, 0.0, 0.0, cv::INTER_LINEAR);
            cv::copyMakeBorder(
                resized,
                temp,
                kEdgeThreshold,
                kEdgeThreshold,
                kEdgeThreshold,
                kEdgeThreshold,
                cv::BORDER_REFLECT_101);
        }
    }
}

void ORBextractor::ComputeKeyPointsOctTree(
    const cv::Mat &mask,
    std::vector<std::vector<cv::KeyPoint>> &allKeypoints) const
{
    allKeypoints.assign(static_cast<std::size_t>(mnLevels), {});
    const bool hasMask = !mask.empty();

    for (int level = 0; level < mnLevels; ++level)
    {
        const std::size_t idx = static_cast<std::size_t>(level);
        const cv::Mat &levelImg = mvImagePyramid[idx];
        const int targetFeatures = mvFeaturesPerLevel[idx];
        if (targetFeatures <= 0)
            continue;

        // 预留 kEdgeThreshold - kFastBorderMargin，使 FAST 忽略 3px 边缘后角点仍位于 [19, dim - 19)
        const int minBorderX = kEdgeThreshold - kFastBorderMargin;
        const int minBorderY = minBorderX;
        const int maxBorderX = levelImg.cols - kEdgeThreshold + kFastBorderMargin;
        const int maxBorderY = levelImg.rows - kEdgeThreshold + kFastBorderMargin;

        const int borderWidth = maxBorderX - minBorderX;
        const int borderHeight = maxBorderY - minBorderY;
        const int fastMargin2 = kFastBorderMargin * 2;
        if (borderWidth <= fastMargin2 || borderHeight <= fastMargin2)
            continue;

        const float widthF = static_cast<float>(borderWidth);
        const float heightF = static_cast<float>(borderHeight);
        const int nCols = std::max(1, static_cast<int>(widthF / static_cast<float>(kCellSize)));
        const int nRows = std::max(1, static_cast<int>(heightF / static_cast<float>(kCellSize)));
        const int wCell = cvCeil(widthF / static_cast<float>(nCols));
        const int hCell = cvCeil(heightF / static_cast<float>(nRows));

        const float levelScale = mvScaleFactor[idx];
        auto filterByMask = [&](std::vector<cv::KeyPoint> &keys, int offsetX, int offsetY)
        {
            if (!hasMask)
                return;

            std::size_t writeIdx = 0;
            for (std::size_t k = 0; k < keys.size(); ++k)
            {
                const float levelX = keys[k].pt.x + static_cast<float>(offsetX);
                const float levelY = keys[k].pt.y + static_cast<float>(offsetY);
                const int x0 = std::clamp(cvRound(levelX * levelScale), 0, mask.cols - 1);
                const int y0 = std::clamp(cvRound(levelY * levelScale), 0, mask.rows - 1);
                if (mask.at<uchar>(y0, x0) != 0)
                    keys[writeIdx++] = keys[k];
            }
            keys.resize(writeIdx);
        };

        std::vector<cv::KeyPoint> toDistributeKeys;
        toDistributeKeys.reserve(static_cast<std::size_t>(mnFeatures) * 10);

        for (int i = 0; i < nRows; ++i)
        {
            const int iniY = minBorderY + i * hCell;
            if (iniY >= maxBorderY - fastMargin2)
                continue;

            const int maxY = std::min(iniY + hCell + fastMargin2, maxBorderY);

            for (int j = 0; j < nCols; ++j)
            {
                const int iniX = minBorderX + j * wCell;
                if (iniX >= maxBorderX - fastMargin2)
                    continue;

                const int maxX = std::min(iniX + wCell + fastMargin2, maxBorderX);

                const cv::Mat cell = levelImg.rowRange(iniY, maxY).colRange(iniX, maxX);
                std::vector<cv::KeyPoint> cellKeys;
                cv::FAST(cell, cellKeys, mnIniThFast, true);
                filterByMask(cellKeys, iniX, iniY);

                // 高阈值无有效角点（含全被掩膜过滤）时回退到低阈值
                if (cellKeys.empty() && mnMinThFast < mnIniThFast)
                {
                    cv::FAST(cell, cellKeys, mnMinThFast, true);
                    filterByMask(cellKeys, iniX, iniY);
                }

                for (cv::KeyPoint &kp : cellKeys)
                {
                    kp.pt.x += static_cast<float>(iniX);
                    kp.pt.y += static_cast<float>(iniY);
                    toDistributeKeys.push_back(kp);
                }
            }
        }

        if (toDistributeKeys.empty())
            continue;

        std::vector<cv::KeyPoint> &levelKeys = allKeypoints[idx];
        levelKeys = DistributeOctTree(
            toDistributeKeys,
            minBorderX,
            maxBorderX,
            minBorderY,
            maxBorderY,
            targetFeatures);

        const float scaledPatchSize = static_cast<float>(kPatchSize) * mvScaleFactor[idx];
        for (cv::KeyPoint &kp : levelKeys)
        {
            kp.octave = level;
            kp.size = scaledPatchSize;
            kp.angle = ComputeOrientationAngle(levelImg, kp.pt, mvUmax);
        }
    }
}

std::vector<cv::KeyPoint> ORBextractor::DistributeOctTree(
    const std::vector<cv::KeyPoint> &toDistributeKeys,
    int minX,
    int maxX,
    int minY,
    int maxY,
    int targetFeatures) const
{
    if (toDistributeKeys.empty() || targetFeatures <= 0 || maxX <= minX || maxY <= minY)
        return {};

    const int width = maxX - minX;
    const int height = maxY - minY;
    const int nIni = std::max(
        1,
        static_cast<int>(std::lround(static_cast<double>(width) / static_cast<double>(height))));
    const double hX = static_cast<double>(width) / static_cast<double>(nIni);

    std::list<ExtractorNode> nodes;
    std::vector<ExtractorNode *> initialNodes;
    initialNodes.reserve(static_cast<std::size_t>(nIni));

    for (int i = 0; i < nIni; ++i)
    {
        const int x0 = minX + static_cast<int>((static_cast<std::int64_t>(width) * i) / nIni);
        const int x1 = (i + 1 == nIni)
                           ? maxX
                           : (minX + static_cast<int>((static_cast<std::int64_t>(width) * (i + 1)) / nIni));

        ExtractorNode node;
        node.mUL = cv::Point2i(x0, minY);
        node.mUR = cv::Point2i(x1, minY);
        node.mBL = cv::Point2i(x0, maxY);
        node.mBR = cv::Point2i(x1, maxY);
        node.mvKeys.reserve(toDistributeKeys.size());

        nodes.push_back(std::move(node));
        initialNodes.push_back(&nodes.back());
    }

    // 将候选关键点按实际整数边界分配至初始水平条带节点
    for (const cv::KeyPoint &kp : toDistributeKeys)
    {
        if (kp.pt.x < static_cast<float>(minX) || kp.pt.x >= static_cast<float>(maxX) ||
            kp.pt.y < static_cast<float>(minY) || kp.pt.y >= static_cast<float>(maxY))
        {
            continue;
        }

        int nodeIdx = std::clamp(
            static_cast<int>((static_cast<double>(kp.pt.x) - static_cast<double>(minX)) / hX),
            0,
            nIni - 1);

        while (nodeIdx + 1 < nIni &&
               kp.pt.x >= static_cast<float>(initialNodes[static_cast<std::size_t>(nodeIdx)]->mUR.x))
        {
            ++nodeIdx;
        }
        while (nodeIdx > 0 &&
               kp.pt.x < static_cast<float>(initialNodes[static_cast<std::size_t>(nodeIdx)]->mUL.x))
        {
            --nodeIdx;
        }

        initialNodes[static_cast<std::size_t>(nodeIdx)]->mvKeys.push_back(kp);
    }

    for (auto it = nodes.begin(); it != nodes.end();)
    {
        if (it->mvKeys.empty())
        {
            it = nodes.erase(it);
            continue;
        }

        if (it->mvKeys.size() == 1 ||
            (it->mUR.x - it->mUL.x <= 1 && it->mBR.y - it->mUL.y <= 1))
        {
            it->mbNoMore = true;
        }
        ++it;
    }

    if (nodes.empty())
        return {};

    std::vector<std::pair<int, ExtractorNode *>> sizeAndNodes;
    sizeAndNodes.reserve(nodes.size() * 4);

    auto insertChild = [&nodes, &sizeAndNodes](ExtractorNode &child)
    {
        if (child.mvKeys.empty())
            return;

        nodes.push_front(std::move(child));
        ExtractorNode &inserted = nodes.front();
        if (!inserted.mbNoMore && inserted.mvKeys.size() > 1)
        {
            inserted.mLit = nodes.begin();
            sizeAndNodes.emplace_back(
                static_cast<int>(inserted.mvKeys.size()),
                &inserted);
        }
    };

    bool isFinished = (static_cast<int>(nodes.size()) >= targetFeatures);

    while (!isFinished)
    {
        bool hasDivided = false;
        sizeAndNodes.clear();

        auto it = nodes.begin();
        while (it != nodes.end())
        {
            if (it->mbNoMore)
            {
                ++it;
                continue;
            }

            if (it->mUR.x - it->mUL.x <= 1 && it->mBR.y - it->mUL.y <= 1)
            {
                it->mbNoMore = true;
                ++it;
                continue;
            }

            ExtractorNode n1;
            ExtractorNode n2;
            ExtractorNode n3;
            ExtractorNode n4;
            DivideNode(*it, n1, n2, n3, n4);
            hasDivided = true;

            insertChild(n1);
            insertChild(n2);
            insertChild(n3);
            insertChild(n4);

            it = nodes.erase(it);
        }

        if (static_cast<int>(nodes.size()) >= targetFeatures || !hasDivided || sizeAndNodes.empty())
        {
            isFinished = true;
        }
        else if (static_cast<int>(nodes.size()) + static_cast<int>(sizeAndNodes.size()) * 3 > targetFeatures)
        {
            // 逼近目标数量时按节点内点数从多到少分裂，尽量保持空间均匀
            std::vector<std::pair<int, ExtractorNode *>> prevSizeAndNodes;
            while (!isFinished)
            {
                bool innerHasDivided = false;
                prevSizeAndNodes.swap(sizeAndNodes);
                sizeAndNodes.clear();

                std::stable_sort(prevSizeAndNodes.begin(), prevSizeAndNodes.end(),
                                 [](const std::pair<int, ExtractorNode *> &a,
                                    const std::pair<int, ExtractorNode *> &b)
                                 {
                                     return a.first < b.first;
                                 });

                for (auto rIt = prevSizeAndNodes.rbegin(); rIt != prevSizeAndNodes.rend(); ++rIt)
                {
                    ExtractorNode *parent = rIt->second;
                    if (parent->mbNoMore ||
                        (parent->mUR.x - parent->mUL.x <= 1 && parent->mBR.y - parent->mUL.y <= 1))
                    {
                        parent->mbNoMore = true;
                        continue;
                    }

                    ExtractorNode n1;
                    ExtractorNode n2;
                    ExtractorNode n3;
                    ExtractorNode n4;
                    DivideNode(*parent, n1, n2, n3, n4);
                    innerHasDivided = true;

                    insertChild(n1);
                    insertChild(n2);
                    insertChild(n3);
                    insertChild(n4);

                    nodes.erase(parent->mLit);
                    if (static_cast<int>(nodes.size()) >= targetFeatures)
                        break;
                }

                if (static_cast<int>(nodes.size()) >= targetFeatures ||
                    !innerHasDivided ||
                    sizeAndNodes.empty())
                {
                    isFinished = true;
                }
            }
        }
    }

    std::vector<cv::KeyPoint> resultKeys;
    resultKeys.reserve(nodes.size());

    for (const ExtractorNode &node : nodes)
    {
        if (node.mvKeys.empty())
            continue;

        const cv::KeyPoint *bestKey = &node.mvKeys[0];
        float maxResponse = bestKey->response;
        for (std::size_t k = 1; k < node.mvKeys.size(); ++k)
        {
            if (node.mvKeys[k].response > maxResponse)
            {
                bestKey = &node.mvKeys[k];
                maxResponse = bestKey->response;
            }
        }
        resultKeys.push_back(*bestKey);
    }

    // 严格兑现头文件“目标保留上限”契约：超出时仅保留响应最高的前 targetFeatures 个点
    if (static_cast<int>(resultKeys.size()) > targetFeatures)
    {
        std::stable_sort(resultKeys.begin(), resultKeys.end(),
                         [](const cv::KeyPoint &a, const cv::KeyPoint &b)
                         {
                             return a.response > b.response;
                         });
        resultKeys.resize(static_cast<std::size_t>(targetFeatures));
    }

    return resultKeys;
}
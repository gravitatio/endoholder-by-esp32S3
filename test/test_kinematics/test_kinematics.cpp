// test_kinematics.cpp — kinematics.h 对齐 Python 金样
// 金样来源：reference/kinematics/ideal_cable_model/验证结果.json
// 容差：1e-4 mm / 1e-4°（float32 相对精度 ~1e-7，1e-4 足够富余）
// 运行：pio test -e native

#include <unity.h>
#include <cstdio>
#include <random>
#include "kinematics.h"

namespace {

constexpr double PI = 3.14159265358979323846;
constexpr double TOL_MM = 1e-4;  // 长度/坐标容差 mm
constexpr double TOL_DEG = 1e-4; // 角度容差 °

// test_model.py vector_lengths 的独立向量几何对拍（双精度，与金样同源但独立路径）
void vectorLengthsD(double x, double y, double out[4],
                    double R = 68.9, double r = 8.77, double h = 95.75, double L = 144.0) {
    const double z = std::sqrt(L * L - x * x - y * y);
    const double theta = std::atan2(std::hypot(x, y), z);
    const double phi = std::atan2(y, x);
    const double ax = -std::sin(phi), ay = std::cos(phi);
    for (int i = 0; i < 4; ++i) {
        const double alpha = i * PI / 2.0; // 0, π/2, π, 3π/2 → (1,0),(0,1),(-1,0),(0,-1)
        const double ex = std::cos(alpha), ey = std::sin(alpha);
        const double dot = ax * ex + ay * ey;
        const double crz = ax * ey - ay * ex;             // axis×e 仅 z 分量非零
        const double rx = ex * std::cos(theta) + ax * dot * (1.0 - std::cos(theta));
        const double ry = ey * std::cos(theta) + ay * dot * (1.0 - std::cos(theta));
        const double rz = crz * std::sin(theta);
        const double bx = x + r * rx, by = y + r * ry, bz = z + r * rz;
        const double axx = R * ex, ayy = R * ey, azz = h;
        out[i] = std::sqrt((axx - bx) * (axx - bx) + (ayy - by) * (ayy - by) + (azz - bz) * (azz - bz));
    }
}

kin::Model m;

void test_valid_model() {
    TEST_ASSERT_TRUE(m.valid());
}

void test_model_constant_k() {
    // k = R - r*h/L = 68.90 - 8.77*95.75/144 ≈ 63.0685586
    TEST_ASSERT_FLOAT_WITHIN(1e-4, 63.0685586, m.k());
}

void test_zero_pose() {
    float len[4];
    TEST_ASSERT_TRUE(m.inverse(0.0f, 0.0f, len));
    for (int i = 0; i < 4; ++i)
        TEST_ASSERT_FLOAT_WITHIN(TOL_MM, 77.09526185181552, len[i]);
}

void test_example_inverse() {
    float len[4];
    TEST_ASSERT_TRUE(m.inverse(20.0f, 10.0f, len));
    const double golden[4] = {61.37718016460017, 70.85008112534508,
                              93.87567825150458, 86.84743149097208};
    for (int i = 0; i < 4; ++i)
        TEST_ASSERT_FLOAT_WITHIN(TOL_MM, golden[i], len[i]);
    kin::Vec3 c;
    TEST_ASSERT_TRUE(m.center(20.0f, 10.0f, c));
    TEST_ASSERT_FLOAT_WITHIN(TOL_MM, 142.25329521666626, c.z);
}

void test_workspace_limits() {
    const float theta_deg = m.thetaMax() * (180.0f / PI);
    TEST_ASSERT_FLOAT_WITHIN(TOL_DEG, 25.0427769654953, theta_deg);
    TEST_ASSERT_FLOAT_WITHIN(TOL_MM, 60.954450088545634, m.rhoMax());
}

void test_boundary_inverse() {
    const float rho = m.rhoMax();
    float len[4];
    TEST_ASSERT_TRUE(m.inverse(rho, 0.0f, len));
    const double golden[4] = {31.000553844943816, 92.39071264646692,
                              127.82124890781641, 92.39071264646692};
    for (int i = 0; i < 4; ++i)
        TEST_ASSERT_FLOAT_WITHIN(TOL_MM, golden[i], len[i]);
    kin::Vec3 c;
    TEST_ASSERT_TRUE(m.center(rho, 0.0f, c));
    TEST_ASSERT_FLOAT_WITHIN(TOL_MM, 130.46284917325315, c.z); // z_min_mm
}

void test_forward_roundtrip() {
    const float pts[][2] = {{0.0f, 0.0f}, {20.0f, 10.0f}, {-30.0f, 12.0f}, {15.0f, -25.0f}};
    for (auto& p : pts) {
        float len[4];
        TEST_ASSERT_TRUE(m.inverse(p[0], p[1], len));
        kin::Vec3 rec;
        TEST_ASSERT_TRUE(m.forward(len, 1e-4f, rec));
        kin::Vec3 c;
        TEST_ASSERT_TRUE(m.center(p[0], p[1], c));
        TEST_ASSERT_FLOAT_WITHIN(TOL_MM, c.x, rec.x);
        TEST_ASSERT_FLOAT_WITHIN(TOL_MM, c.y, rec.y);
        TEST_ASSERT_FLOAT_WITHIN(TOL_MM, c.z, rec.z);
    }
}

// 随机 1000 组：逆解 vs 独立向量几何；正解回代误差
void test_random_geometry_consistency() {
    std::mt19937 rng(20261113); // 与 test_model.py 同种子
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    double worst_geometry = 0.0, worst_roundtrip = 0.0;
    for (int i = 0; i < 1000; ++i) {
        const double rho = double(m.rhoMax()) * std::sqrt(u01(rng)) * 0.999;
        const double phi = u01(rng) * 2.0 * PI - PI;
        const double x = rho * std::cos(phi), y = rho * std::sin(phi);
        float len[4];
        TEST_ASSERT_TRUE(m.inverse(float(x), float(y), len));
        double direct[4];
        vectorLengthsD(x, y, direct);
        for (int j = 0; j < 4; ++j)
            worst_geometry = std::max(worst_geometry, std::fabs(double(len[j]) - direct[j]));
        kin::Vec3 rec;
        TEST_ASSERT_TRUE(m.forward(len, 1e-4f, rec));
        kin::Vec3 c;
        TEST_ASSERT_TRUE(m.center(float(x), float(y), c));
        const double d = std::sqrt(double(rec.x - c.x) * (rec.x - c.x) +
                                   double(rec.y - c.y) * (rec.y - c.y) +
                                   double(rec.z - c.z) * (rec.z - c.z));
        worst_roundtrip = std::max(worst_roundtrip, d);
    }
    // 注意：PIO 默认 unity_config 定义 UNITY_EXCLUDE_DOUBLE，double 型断言会截断成 int，
    // 因此这里用显式比较（TOL_MM=1e-4 mm）。
    char msg[96];
    std::snprintf(msg, sizeof(msg), "worst_geometry=%.6g mm  worst_roundtrip=%.6g mm",
                  worst_geometry, worst_roundtrip);
    TEST_MESSAGE(msg);
    TEST_ASSERT_TRUE(worst_geometry < TOL_MM);
    TEST_ASSERT_TRUE(worst_roundtrip < TOL_MM);
}

void test_out_of_workspace_rejected() {
    float len[4] = {-1, -1, -1, -1};
    TEST_ASSERT_FALSE(m.inverse(m.rhoMax() + 0.01f, 0.0f, len));
    TEST_ASSERT_FALSE(m.inverse(NAN, 0.0f, len));
    // 输出参数保持调用前值（bool 语义：失败不动输出）
    TEST_ASSERT_EQUAL_FLOAT(-1, len[0]);
}

void test_forward_tolerant_accepts_common_mode_offset() {
    float len[4];
    TEST_ASSERT_TRUE(m.inverse(20.0f, 10.0f, len));
    kin::Vec3 strict{};
    // 四路整体短 2.3 mm（绳伸长/机架形变）：严格正解必须拒绝，带共模容差必须接受。
    float common[4];
    for (int i = 0; i < 4; ++i) common[i] = len[i] - 2.3f;
    TEST_ASSERT_FALSE(m.forward(common, 2.0f, strict));
    kin::Vec3 rec{};
    TEST_ASSERT_TRUE(m.forwardTolerant(common, 2.0f, 4.0f, rec));
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 20.0f, rec.x);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 10.0f, rec.y);
    // 修正后的 z 应回到球面，而不是被共模偏移抬高。
    TEST_ASSERT_FLOAT_WITHIN(0.3f, std::sqrt(144.0f * 144.0f - rec.x * rec.x - rec.y * rec.y), rec.z);
    // 共模超过容差 → 拒绝
    float huge[4];
    for (int i = 0; i < 4; ++i) huge[i] = len[i] - 6.0f;
    TEST_ASSERT_FALSE(m.forwardTolerant(huge, 2.0f, 4.0f, rec));
}

void test_forward_tolerant_still_rejects_single_axis_error() {
    float len[4];
    TEST_ASSERT_TRUE(m.inverse(20.0f, 10.0f, len));
    // 只有一路异常（断线/方向符号错）：共模容差救不了，必须拒绝。
    float one[4] = {len[0], len[1], len[2], len[3]};
    one[2] += 6.0f;
    kin::Vec3 rec{};
    TEST_ASSERT_FALSE(m.forwardTolerant(one, 2.0f, 4.0f, rec));
    // 与日志同型：四路同向 −2.3 但有 0.5 mm 的轴间散布 → 仍在轴容差内接受
    float spread[4] = {len[0] - 2.3f, len[1] - 1.8f, len[2] - 2.3f, len[3] - 2.8f};
    TEST_ASSERT_TRUE(m.forwardTolerant(spread, 2.0f, 4.0f, rec));
}

void test_invalid_lengths_rejected() {
    kin::Vec3 out;
    const float bad1[4] = {0, 1, 2, 3};
    const float bad2[4] = {NAN, 1, 2, 3};
    const float bad3[4] = {100, 100, 100, 100};
    TEST_ASSERT_FALSE(m.forward(bad1, 1e-4f, out));
    TEST_ASSERT_FALSE(m.forward(bad2, 1e-4f, out));
    TEST_ASSERT_FALSE(m.forward(bad3, 1e-4f, out));
    // 扰动 0.01 mm 即不相容（与 test_model.py 一致）
    float len[4];
    TEST_ASSERT_TRUE(m.inverse(20.0f, 10.0f, len));
    len[0] += 0.01f;
    TEST_ASSERT_FALSE(m.forward(len, 1e-4f, out));
}

void test_below_base_geometry_matches_vectors_and_roundtrips() {
    const kin::Model below(68.9f,16.0f,95.75f,89.0f);
    TEST_ASSERT_TRUE(below.valid());
    TEST_ASSERT_FLOAT_WITHIN(0.0001f,51.983243f,below.rhoMax());
    for (int ir=0;ir<=10;++ir) for (int a=0;a<24;++a) {
        const float rho=below.rhoMax()*ir/10*0.9999f;
        const float x=rho*std::cos(a*PI/12), y=rho*std::sin(a*PI/12);
        float lengths[4]; double direct[4]; kin::Vec3 recovered;
        TEST_ASSERT_TRUE(below.inverse(x,y,lengths));
        vectorLengthsD(x,y,direct,68.9,16.0,95.75,89.0);
        for(int i=0;i<4;++i) TEST_ASSERT_FLOAT_WITHIN(0.0001f,direct[i],lengths[i]);
        TEST_ASSERT_TRUE(below.forward(lengths,0.0002f,recovered));
        TEST_ASSERT_FLOAT_WITHIN(0.0001f,x,recovered.x);
        TEST_ASSERT_FLOAT_WITHIN(0.0001f,y,recovered.y);
    }
}

void test_below_base_near_plane_stops_before_first_crossing() {
    const kin::Model below(68.9f,16.0f,89.5f,89.0f);
    TEST_ASSERT_TRUE(below.valid());
    const float angle=below.thetaMax();
    TEST_ASSERT_FLOAT_WITHIN(0.0001f,1.9814523f,angle*180/PI);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f,89.5f,89*std::cos(angle)+16*std::sin(angle));
    float lengths[4];
    TEST_ASSERT_FALSE(below.inverse(below.rhoMax()+0.01f,0,lengths));
    TEST_ASSERT_TRUE(89*std::cos(angle+0.001f)+16*std::sin(angle+0.001f)>89.5f);
    const kin::Model tangent(68.9f,16.0f,std::hypot(89.0f,16.0f),89.0f);
    TEST_ASSERT_TRUE(tangent.rhoMax()>40); // touching without crossing creates no forbidden band
}

void test_l117_inverse_matches_independent_attachment_distances_at_boundary() {
    const kin::Model current(68.9f,16.0f,95.75f,117.0f);
    double worst=0;
    // Independent Rodrigues rotation of each attachment, not an inverse/forward
    // roundtrip through the same algebra. Include the whole 30 mm operating disk.
    for(int ir=0;ir<=30;++ir) for(int a=0;a<72;++a) {
        const float x=ir*std::cos(a*PI/36),y=ir*std::sin(a*PI/36);
        float lengths[4];double direct[4];
        TEST_ASSERT_TRUE(current.inverse(x,y,lengths));
        vectorLengthsD(x,y,direct,68.9,16.0,95.75,117.0);
        for(int i=0;i<4;++i)worst=std::max(worst,std::fabs(lengths[i]-direct[i]));
    }
    char msg[100];std::snprintf(msg,sizeof(msg),"L117: 2232 poses, worst independent geometry error=%.9g mm",worst);
    TEST_MESSAGE(msg);
    TEST_ASSERT_TRUE(worst<0.0001);
}

void test_invalid_geometry_never_creates_a_valid_zero_length() {
    const kin::Model invalid[]={kin::Model(68.9f,16,89,89),kin::Model(68.9f,16,95.75f,INFINITY),
        kin::Model(68.9f,16,NAN,89),kin::Model(1,2,95,144),kin::Model(60,15,400,100)};
    for(const auto& bad:invalid) {
        TEST_ASSERT_FALSE(bad.valid());
        float lengths[4]={1,2,3,4}; const float saved[4]={1,2,3,4};
        kin::Vec3 point{1,2,3};
        TEST_ASSERT_FALSE(bad.inverse(0,0,lengths));
        TEST_ASSERT_EQUAL_FLOAT_ARRAY(saved,lengths,4);
        TEST_ASSERT_FALSE(bad.center(0,0,point));
        TEST_ASSERT_EQUAL_FLOAT(3,point.z);
    }
}

} // namespace

void setUp(void) {}
void tearDown(void) {}

int main(int argc, char** argv) {
    UNITY_BEGIN();
    RUN_TEST(test_valid_model);
    RUN_TEST(test_model_constant_k);
    RUN_TEST(test_zero_pose);
    RUN_TEST(test_example_inverse);
    RUN_TEST(test_workspace_limits);
    RUN_TEST(test_boundary_inverse);
    RUN_TEST(test_forward_roundtrip);
    RUN_TEST(test_random_geometry_consistency);
    RUN_TEST(test_out_of_workspace_rejected);
    RUN_TEST(test_forward_tolerant_accepts_common_mode_offset);
    RUN_TEST(test_forward_tolerant_still_rejects_single_axis_error);
    RUN_TEST(test_invalid_lengths_rejected);
    RUN_TEST(test_below_base_geometry_matches_vectors_and_roundtrips);
    RUN_TEST(test_below_base_near_plane_stops_before_first_crossing);
    RUN_TEST(test_l117_inverse_matches_independent_attachment_distances_at_boundary);
    RUN_TEST(test_invalid_geometry_never_creates_a_valid_zero_length);
    return UNITY_END();
}

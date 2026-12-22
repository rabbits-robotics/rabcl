#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "rabcl/controller/motion_sequence.hpp"

namespace rabcl
{

namespace
{
constexpr float DT = 0.01f;
constexpr double TOL = 1e-4;
const float NaN = std::numeric_limits<float>::quiet_NaN();

void Play(MotionSequence & seq, int n, float dt = DT)
{
  for (int i = 0; i < n; ++i) {
    seq.Update(dt);
  }
}
}  // namespace

TEST(MotionSequenceTest, MovesAtRateThenHolds)
{
  MotionSequence seq({{0, 0.4f, 0.5f, 1.0f}}, 1, 1);
  EXPECT_FALSE(seq.finished());
  EXPECT_EQ(seq.started(), 1);
  EXPECT_NEAR(seq.offset(0), 0.0, TOL);
  Play(seq, 40);  // 0.4 s
  EXPECT_NEAR(seq.offset(0), 0.2, TOL);
  EXPECT_FLOAT_EQ(seq.velocity(0), 0.5f);
  EXPECT_TRUE(seq.moving());
  EXPECT_NEAR(seq.step_time(), 0.4f, 1e-4f);
  Play(seq, 90);  // 1.3 s（0.8 s で着いて、止めている）
  EXPECT_NEAR(seq.offset(0), 0.4, TOL);
  EXPECT_FLOAT_EQ(seq.velocity(0), 0.0f);
  EXPECT_FALSE(seq.moving());
  EXPECT_FALSE(seq.finished());
  Play(seq, 60);  // 1.9 s
  EXPECT_TRUE(seq.finished());
  EXPECT_NEAR(seq.offset(0), 0.4, TOL);
  EXPECT_FLOAT_EQ(seq.velocity(0), 0.0f);
  EXPECT_FALSE(seq.moving());
}

TEST(MotionSequenceTest, NegativeDeltaMovesBackward)
{
  MotionSequence seq({{0, -0.3f, 1.0f, 0.5f}}, 1, 1);
  Play(seq, 10);
  EXPECT_NEAR(seq.offset(0), -0.1, TOL);
  EXPECT_FLOAT_EQ(seq.velocity(0), -1.0f);
  Play(seq, 30);
  EXPECT_NEAR(seq.offset(0), -0.3, TOL);
}

// 次の段へ進んでも、前の段で動かした分は残る。速さは、動かしている段のチャンネルだけ
TEST(MotionSequenceTest, AdvancesThroughStepsOnSeparateChannels)
{
  MotionSequence seq({{0, 0.2f, 1.0f, 0.3f}, {1, -1.0f, 2.0f, 0.5f}}, 2, 1);
  Play(seq, 10);
  EXPECT_EQ(seq.step(), 0);
  EXPECT_FLOAT_EQ(seq.velocity(0), 1.0f);
  EXPECT_FLOAT_EQ(seq.velocity(1), 0.0f);
  Play(seq, 65);  // 0.75 s: 2 段目に入って 0.25 s
  EXPECT_EQ(seq.step(), 1);
  EXPECT_EQ(seq.started(), 2);
  EXPECT_NEAR(seq.offset(0), 0.2, TOL);
  EXPECT_NEAR(seq.offset(1), -0.5, 1e-3);
  EXPECT_FLOAT_EQ(seq.velocity(0), 0.0f);
  EXPECT_FLOAT_EQ(seq.velocity(1), -2.0f);
  Play(seq, 100);
  EXPECT_TRUE(seq.finished());
  EXPECT_EQ(seq.step(), 1);
  EXPECT_NEAR(seq.offset(0), 0.2, TOL);
  EXPECT_NEAR(seq.offset(1), -1.0, TOL);
}

TEST(MotionSequenceTest, SameChannelAccumulates)
{
  MotionSequence seq({{0, 0.3f, 1.0f, 0.1f}, {0, 0.3f, 1.0f, 0.1f}, {0, -0.1f, 1.0f, 0.1f}}, 1, 1);
  Play(seq, 200);
  EXPECT_TRUE(seq.finished());
  EXPECT_NEAR(seq.offset(0), 0.5, TOL);
}

TEST(MotionSequenceTest, LargeDtDoesNotExceedDelta)
{
  MotionSequence seq({{0, 0.4f, 0.5f, 1.0f}, {0, 0.1f, 0.5f, 1.0f}}, 1, 1);
  seq.Update(1.0f);  // 1 段目の途中（着いて、止めている）
  EXPECT_NEAR(seq.offset(0), 0.4, TOL);
  seq.Update(100.0f);  // 2 段ともまとめて終わる
  EXPECT_TRUE(seq.finished());
  EXPECT_NEAR(seq.offset(0), 0.5, TOL);
}

TEST(MotionSequenceTest, RepeatsTheWholeList)
{
  MotionSequence seq({{0, 0.2f, 1.0f, 0.3f}, {0, -0.2f, 1.0f, 0.3f}}, 1, 2);
  Play(seq, 110);  // 1 周は 1.0 s
  EXPECT_EQ(seq.cycle(), 1);
  EXPECT_EQ(seq.step(), 0);
  EXPECT_EQ(seq.started(), 3);
  EXPECT_NEAR(seq.offset(0), 0.1, 1e-3);
  EXPECT_FALSE(seq.finished());
  Play(seq, 100);
  EXPECT_TRUE(seq.finished());
  EXPECT_EQ(seq.cycle(), 2);
  EXPECT_EQ(seq.started(), 4);
  EXPECT_NEAR(seq.offset(0), 0.0, TOL);
}

TEST(MotionSequenceTest, RepeatZeroNeverFinishes)
{
  MotionSequence seq({{0, 0.3f, 1.0f, 0.2f}, {0, -0.3f, 1.0f, 0.2f}}, 1, 0);
  Play(seq, 100 * 100);  // 100 周
  EXPECT_FALSE(seq.finished());
  EXPECT_NEAR(seq.cycle(), 100, 1);
  Play(seq, 1);
  EXPECT_GE(seq.offset(0), -1e-3);
  EXPECT_LE(seq.offset(0), 0.3 + 1e-3);
}

TEST(MotionSequenceTest, ZeroDeltaStepOnlyWaits)
{
  MotionSequence seq({{0, 0.0f, 0.0f, 0.5f}, {0, 0.1f, 1.0f, 0.0f}}, 1, 1);
  Play(seq, 25);
  EXPECT_EQ(seq.step(), 0);
  EXPECT_FALSE(seq.moving());
  EXPECT_FLOAT_EQ(seq.velocity(0), 0.0f);
  EXPECT_NEAR(seq.offset(0), 0.0, TOL);
  Play(seq, 30);  // 0.55 s: 2 段目に入って 0.05 s
  EXPECT_EQ(seq.step(), 1);
  EXPECT_TRUE(seq.moving());
  EXPECT_NEAR(seq.offset(0), 0.05, 1e-3);
}

TEST(MotionSequenceTest, SkipsInvalidSteps)
{
  const std::vector<MotionStep> steps = {
    {0, 0.5f, 0.0f, 1.0f},   // 動かすのに、速さが 0
    {0, 0.5f, -1.0f, 1.0f},  // 速さが負
    {2, 0.5f, 1.0f, 1.0f},   // チャンネルが範囲の外
    {-1, 0.5f, 1.0f, 1.0f},
    {0, NaN, 1.0f, 1.0f},
    {0, 0.5f, NaN, 1.0f},
    {0, 0.5f, 1.0f, NaN},
    {0, 0.5f, 1.0f, -0.1f},  // 止める時間が負
    {0, 0.0f, 1.0f, 0.0f},   // 長さが 0
    {0, 0.0f, 1.0f, 1e-4f},  // 長さが 1 ms より短い
    {0, 1e-5f, 1.0f, 0.0f},
    {1, 0.1f, 1.0f, 0.1f},   // 使える
  };
  for (size_t i = 0; i + 1 < steps.size(); ++i) {
    EXPECT_FALSE(MotionSequence::Valid(steps[i], 2)) << i;
  }
  EXPECT_TRUE(MotionSequence::Valid(steps.back(), 2));
  MotionSequence seq(steps, 2, 1);
  EXPECT_FALSE(seq.finished());
  EXPECT_EQ(seq.step(), 11);
  EXPECT_EQ(seq.started(), 1);
  Play(seq, 30);
  EXPECT_TRUE(seq.finished());
  EXPECT_NEAR(seq.offset(0), 0.0, TOL);
  EXPECT_NEAR(seq.offset(1), 0.1, TOL);
}

TEST(MotionSequenceTest, NoValidStepIsFinishedFromTheStart)
{
  MotionSequence empty({}, 1, 0);
  EXPECT_TRUE(empty.finished());
  empty.Update(DT);
  EXPECT_TRUE(empty.finished());
  MotionSequence invalid({{0, 0.5f, 0.0f, 1.0f}, {0, 0.0f, 1.0f, 0.0f}}, 1, 0);
  EXPECT_TRUE(invalid.finished());
  invalid.Update(DT);
  EXPECT_NEAR(invalid.offset(0), 0.0, TOL);
  MotionSequence no_channel({{0, 0.5f, 1.0f, 1.0f}}, 0, 1);
  EXPECT_TRUE(no_channel.finished());
}

TEST(MotionSequenceTest, BadDtDoesNothing)
{
  MotionSequence seq({{0, 0.4f, 0.5f, 1.0f}}, 1, 1);
  Play(seq, 10);
  seq.Update(0.0f);
  seq.Update(-1.0f);
  seq.Update(NaN);
  seq.Update(std::numeric_limits<float>::infinity());
  EXPECT_NEAR(seq.offset(0), 0.05, TOL);
  EXPECT_FALSE(seq.finished());
}

TEST(MotionSequenceTest, OutOfRangeChannelReadsZero)
{
  MotionSequence seq({{0, 0.4f, 0.5f, 1.0f}}, 1, 1);
  Play(seq, 10);
  EXPECT_EQ(seq.offset(-1), 0.0);
  EXPECT_EQ(seq.offset(1), 0.0);
  EXPECT_FLOAT_EQ(seq.velocity(-1), 0.0f);
  EXPECT_FLOAT_EQ(seq.velocity(1), 0.0f);
}

TEST(MotionSequenceTest, ResetStartsOver)
{
  MotionSequence seq({{0, 0.2f, 1.0f, 0.1f}, {0, 0.2f, 1.0f, 0.1f}}, 1, 1);
  Play(seq, 100);
  EXPECT_TRUE(seq.finished());
  seq.Reset();
  EXPECT_FALSE(seq.finished());
  EXPECT_EQ(seq.step(), 0);
  EXPECT_EQ(seq.cycle(), 0);
  EXPECT_EQ(seq.started(), 1);
  EXPECT_NEAR(seq.offset(0), 0.0, TOL);
  Play(seq, 10);
  EXPECT_NEAR(seq.offset(0), 0.1, TOL);
}

// 並び 1 周より長い dt は、周の単位でまとめて進める（1 周で +0.5 ずつ進む並び）
TEST(MotionSequenceTest, LongDtAdvancesWholeCycles)
{
  MotionSequence seq({{0, 0.5f, 1.0f, 0.5f}}, 1, 0);  // 1 周 1.0 s
  seq.Update(0.25f);
  seq.Update(1000.0f);
  EXPECT_FALSE(seq.finished());
  EXPECT_NEAR(seq.offset(0), 500.25, 1e-6);
  EXPECT_EQ(seq.cycle(), 1000);
  EXPECT_EQ(seq.started(), 1001);
  EXPECT_TRUE(seq.moving());
}

// どれだけ大きい dt でも戻ってくる（止めるまで繰り返す並びで、回り続けない）
TEST(MotionSequenceTest, HugeDtReturns)
{
  MotionSequence forever({{0, 0.3f, 1.0f, 0.2f}, {0, -0.3f, 1.0f, 0.2f}}, 1, 0);
  forever.Update(3.0e38f);
  EXPECT_FALSE(forever.finished());
  EXPECT_GE(forever.offset(0), -1e-3);
  EXPECT_LE(forever.offset(0), 0.3 + 1e-3);
  forever.Update(0.01f);
  EXPECT_FALSE(forever.finished());

  MotionSequence three({{0, 0.3f, 1.0f, 0.2f}, {0, -0.2f, 1.0f, 0.2f}}, 1, 3);
  three.Update(3.0e38f);
  EXPECT_TRUE(three.finished());
  EXPECT_EQ(three.cycle(), 3);
  EXPECT_EQ(three.started(), 6);
  EXPECT_NEAR(three.offset(0), 0.3, 1e-5);  // 1 周で +0.1
}

}  // namespace rabcl

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

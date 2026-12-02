// Run the actual firmware command/phase code with deterministic bus snapshots.
#include <unity.h>
#include "Arduino.h"
uint32_t fakeNow=100;
FakeSerial Serial,Serial1;
#include "../../src/main.cpp"
#include "../../src/protocol.cpp"
static int16_t fakePos[4],fakeLoad[4],fakeGoal[4];
static uint8_t fakeMask=15;
static int fakeWrites=0;
static bool fakeTorqueOk=true;
static uint16_t fakeSpeed[4];
bool ServoBus::init() { multiTurnMask_=15; return syncFeedback(); }
void ServoBus::shutdown() { haveLastAll_=false; }
bool ServoBus::ping(uint8_t) { return true; }
bool ServoBus::setTorque(uint8_t,bool) { return true; }
bool ServoBus::setTorqueAll(bool) { return fakeTorqueOk; }
int ServoBus::readVoltage(uint8_t) { return 120; }
int ServoBus::readTemp(uint8_t) { return 30; }
bool ServoBus::retryMultiTurn() { return false; }
bool ServoBus::syncFeedback() {
 lastMask_=fakeMask; haveLastAll_=true;
 failTicks_=fakeMask==15?0:FEEDBACK_STALE_TICKS;
 for(int i=0;i<4;++i) { pos[i]=fakePos[i]; load[i]=fakeLoad[i]; speed[i]=0; moving[i]=0; }
 return fakeMask==15;
}
bool ServoBus::writePos(uint8_t id,int16_t p,uint16_t) { fakeGoal[id-1]=p; ++fakeWrites; return true; }
bool ServoBus::syncWritePos(const int16_t p[4],uint16_t) { for(int i=0;i<4;++i) fakeGoal[i]=p[i]; ++fakeWrites; return true; }
bool ServoBus::syncWritePos(const int16_t p[4],const uint16_t sp[4]) {
 for(int i=0;i<4;++i) fakeSpeed[i]=sp[i];
 return syncWritePos(p,1);
}
void Stepper::stop() {}
void Stepper::feed(int32_t) {}
void Stepper::init(QueueHandle_t) {}
bool Stepper::isRunning() { return false; }
int32_t Stepper::getPosition() { return 0; }
uint32_t Stepper::droppedEvents() { return 0; }
void setUp() {
 gCtx=MotionCtx{}; gState=SharedState{}; gDiag=DiagReport{};
 fakeNow=100; fakeWrites=0; fakeMask=15; Serial.output.clear(); parseMode=Mode::STANDBY; queuedModeSequence=0;
 fakeTorqueOk=true;
 cmdQueue=xQueueCreate(8,sizeof(CmdMsg)); eventQueue=xQueueCreate(8,sizeof(EventMsg)); stepQueue=xQueueCreate(8,sizeof(StepEventMsg));
 gState.zeroed=zeroref::loadPreset(true,ZERO_PRESET_COUNTS,0,0,gCtx.model,gState.zeroRef,gState.zeroLen);
 for(int i=0;i<4;++i) { fakePos[i]=fakeGoal[i]=ZERO_PRESET_COUNTS[i]; fakeLoad[i]=70; }
 gCtx.busActive=gCtx.bus.init(); updateFb();
}
void tearDown() { delete cmdQueue; delete eventQueue; delete stepQueue; }
static void command(const char* line) {
 auto r=pcore::parseLine(line,gState.mode);
 TEST_ASSERT_EQUAL_INT((int)pcore::ParseOutcome::QUEUE,(int)r.outcome);
 handleCmd(r.cmd);
}
static void tick(unsigned ms=20) {
 fakeNow+=ms; gCtx.bus.syncFeedback(); updateFb();
 if(gCtx.moveActive) advanceMove(); else advanceLoadHold();
}
static void drain() { EventMsg e; while(xQueueReceive(eventQueue,&e,0)==pdTRUE) handleEvent(e); }
static void test_start_ack_waits_for_settled_full_tension() {
 for(int i=0;i<4;++i) fakeLoad[i]=40;
 command("START"); drain();
 TEST_ASSERT_EQUAL_STRING("",Serial.output.c_str());
 for(int i=0;i<10;++i) tick(); drain();
 TEST_ASSERT_TRUE(Serial.output.find("OK,START")==std::string::npos);
 TEST_ASSERT_TRUE(fakeGoal[0]>fakePos[0]);
}
static void test_start_already_loaded_still_waits_for_settle() {
 command("START"); drain();
 TEST_ASSERT_TRUE(Serial.output.find("OK,START")==std::string::npos);
 for(int i=0;i<12;++i) tick(); drain();
 TEST_ASSERT_TRUE(Serial.output.find("OK,START")!=std::string::npos);
}

static void ready() {
 command("START"); for(int i=0;i<12;++i) tick(); drain();
 TEST_ASSERT_TRUE(gState.yawReady); TEST_ASSERT_FALSE(gCtx.moveActive);
 Serial.output.clear();
}
static void followTargets() { for(int i=0;i<4;++i) fakePos[i]=fakeGoal[i]; }
static void finishFollowing() {
 for(int i=0;i<200 && gCtx.moveActive;++i) { followTargets(); tick(); }
 drain();
}
static void test_start_40_tightens_then_zeros_only_after_70() {
 for(int i=0;i<4;++i) fakeLoad[i]=40;
 command("START"); for(int i=0;i<10;++i) tick();
 TEST_ASSERT_FALSE(gState.yawReady);
 followTargets(); for(int i=0;i<4;++i) fakeLoad[i]=70;
 for(int i=0;i<12;++i) tick(); drain();
 TEST_ASSERT_TRUE(gState.yawReady);
 TEST_ASSERT_FLOAT_WITHIN(0.001f,0,gState.yaw);
 TEST_ASSERT_TRUE(Serial.output.find("OK,START")!=std::string::npos);
}
static void test_move_not_ready_does_not_release_any_cable() {
 command("START"); const int writes=fakeWrites;
 command("MOVE 0 0 10"); drain();
 TEST_ASSERT_EQUAL_INT(writes,fakeWrites);
 TEST_ASSERT_TRUE(Serial.output.find("NOT_READY")!=std::string::npos);
}
static void test_pure_yaw_direction_and_absolute_repeat() {
 ready(); command("MOVE 0 0 10");
 TEST_ASSERT_EQUAL_INT(ZERO_PRESET_COUNTS[0]-30,fakeGoal[0]);
 finishFollowing();
 TEST_ASSERT_TRUE(Serial.output.find("EVT,MOVE,DONE")!=std::string::npos);
 const int expected[4]={88,-88,88,-88};
 for(int i=0;i<4;++i) TEST_ASSERT_INT_WITHIN(1,ZERO_PRESET_COUNTS[i]+expected[i],fakePos[i]);
 TEST_ASSERT_FLOAT_WITHIN(0.2f,10,gState.yaw);
 command("MOVE 0 0 10"); finishFollowing();
 for(int i=0;i<4;++i) TEST_ASSERT_INT_WITHIN(1,ZERO_PRESET_COUNTS[i]+expected[i],fakePos[i]);
}
static void test_full_540_degree_move_has_540_degree_time_budget() {
 ready(); command("MOVE 0 0 -270"); finishFollowing();
 TEST_ASSERT_FLOAT_WITHIN(0.2f,-270,gState.yaw);
 command("MOVE 0 0 270");
 for(int i=0;i<12 && gCtx.movePhase==MovePhase::PRE_RELAXING;++i) { followTargets();tick(); }
 TEST_ASSERT_EQUAL_INT((int)MovePhase::APPROACHING,(int)gCtx.movePhase);
 const uint32_t yawMs=(uint32_t)std::ceil(540.0f*1000/YAW_MAX_DEG_PER_S);
 TEST_ASSERT_TRUE(gCtx.moveDeadlineMs-gCtx.moveWaitStartMs>=
                  (uint32_t)(yawMs*MOVE_TIMEOUT_FACTOR)*MOVE_TIMEOUT_SCALE);
 finishFollowing(); TEST_ASSERT_FLOAT_WITHIN(0.2f,270,gState.yaw);
}
static void test_stop_and_hold_never_reset_yaw_origin() {
 ready(); command("MOVE 0 0 30"); finishFollowing();
 const float origin=gCtx.yawOrigin;
 command("STOP"); tick();
 TEST_ASSERT_TRUE(gState.yawReady);
 TEST_ASSERT_FLOAT_WITHIN(0.2f,30,gState.yaw);
 TEST_ASSERT_EQUAL_FLOAT(origin,gCtx.yawOrigin);
 command("START"); for(int i=0;i<12;++i) tick(); drain();
 TEST_ASSERT_FLOAT_WITHIN(0.001f,0,gState.yaw);
 TEST_ASSERT_FLOAT_WITHIN(0.2f,30,gCtx.yawOrigin-origin);
}
static void test_start_failure_stop_and_timeout_never_ack_success() {
 command("START"); command("STOP");
 for(int i=0;i<12;++i) tick(); drain();
 TEST_ASSERT_FALSE(gState.yawReady);
 TEST_ASSERT_TRUE(Serial.output.find("ERR,START,ABORTED")!=std::string::npos);
 TEST_ASSERT_TRUE(Serial.output.find("OK,START")==std::string::npos);
 Serial.output.clear(); command("START");
 tick(START_TENSION_TIMEOUT_MS+1); drain();
 TEST_ASSERT_FALSE(gState.yawReady);
 TEST_ASSERT_TRUE(Serial.output.find("ERR,START,TIMEOUT")!=std::string::npos);
}
static void test_failed_zero_preserves_reference() {
 int32_t refs[4]; for(int i=0;i<4;++i) refs[i]=gState.zeroRef[i];
 command("ZERO 1000 1000");drain();
 TEST_ASSERT_TRUE(gState.zeroed);
 TEST_ASSERT_EQUAL_INT32_ARRAY(refs,gState.zeroRef,4);
}
static void test_tension_overload_is_confirmed_and_aborts_start() {
 for(int i=0;i<4;++i) fakeLoad[i]=MOVE_LOAD_HARD_ABORT;
 command("START");for(int i=0;i<14;++i) tick();drain();
 TEST_ASSERT_FALSE(gState.yawReady);
 TEST_ASSERT_TRUE(Serial.output.find("ERR,START,OVERLOAD")!=std::string::npos);
}
static void test_busy_start_cannot_reset_active_move() {
 ready();command("MOVE 5 5 20");const auto before=gCtx.target;
 command("START");drain();
 TEST_ASSERT_TRUE(gCtx.moveActive);
 TEST_ASSERT_EQUAL_FLOAT(before.yaw,gCtx.target.yaw);
 TEST_ASSERT_TRUE(Serial.output.find("ERR,START,BUSY")!=std::string::npos);
}
static void test_mixed_pose_roundtrip_and_new_zero() {
 ready();command("MOVE 20 10 -90"); finishFollowing();
 TEST_ASSERT_FLOAT_WITHIN(0.05f,20,gState.x);
 TEST_ASSERT_FLOAT_WITHIN(0.05f,10,gState.y);
 TEST_ASSERT_FLOAT_WITHIN(0.2f,-90,gState.yaw);
 command("STANDBY");command("ZERO 20 10");tick();
 TEST_ASSERT_FALSE(gState.yawReady);
 ready();command("MOVE 20 10 10");finishFollowing();
 TEST_ASSERT_FLOAT_WITHIN(0.05f,20,gState.x);
 TEST_ASSERT_FLOAT_WITHIN(0.05f,10,gState.y);
 TEST_ASSERT_FLOAT_WITHIN(0.2f,10,gState.yaw);
}
static void test_feedback_loss_aborts_start_without_zero() {
 command("START");fakeMask=7;
 for(int i=0;i<60;++i) tick();drain();
 TEST_ASSERT_FALSE(gState.yawReady);
 TEST_ASSERT_TRUE(Serial.output.find("ERR,START,NO_FEEDBACK")!=std::string::npos);
}
static void test_background_tightening_keeps_yaw_reference_and_target() {
 ready();command("MOVE 0 0 30");finishFollowing();
 float origin=gCtx.yawOrigin;
 fakeLoad[0]=29;
 for(int i=0;i<12;++i) { followTargets();tick(); }
 fakeLoad[0]=70;
 for(int i=0;i<25;++i) { followTargets();tick(); }
 TEST_ASSERT_EQUAL_FLOAT(origin,gCtx.yawOrigin);
 TEST_ASSERT_EQUAL_FLOAT(30,gState.targetYaw);
 TEST_ASSERT_FLOAT_WITHIN(YAW_DONE_TOL_DEG,30,gState.yaw);
}
static void test_correction_preserves_loaded_error_and_finishes_at_pose() {
 ready();
 gCtx.target={0,0,10}; gCtx.moveActive=true; gCtx.approachPass=1;
 gCtx.operationStartMs=millis(); gState.targetYaw=10;
 float lengths[4]; TEST_ASSERT_TRUE(gCtx.yawModel.inverse(gCtx.target,lengths));
 for(int i=0;i<4;++i) {
  fakePos[i]=dmath::positionFromCableLength(lengths[i],gState.zeroLen[i],gState.zeroRef[i],SERVO_CABLE_LENGTH_SIGN[i]);
  gCtx.moveGoalAbs[i]=fakePos[i]+20; // taut cable retains preload error
 }
 startApproachFromHere();
 for(int i=0;i<20;++i) tick(); drain();
 TEST_ASSERT_FALSE(gCtx.moveActive);
 TEST_ASSERT_TRUE(Serial.output.find("EVT,MOVE,DONE")!=std::string::npos);
 for(int i=0;i<4;++i) TEST_ASSERT_EQUAL_INT(fakePos[i]+20,fakeGoal[i]);
}
static void test_hold_correction_accepts_loaded_position_error() {
 ready();
 int16_t loadedGoal[4];
 for(int i=0;i<4;++i) loadedGoal[i]=fakePos[i]+20;
 TEST_ASSERT_TRUE(gCtx.loadHold.retarget(loadedGoal,millis()));
 for(int i=0;i<15;++i) tick(); drain();
 TEST_ASSERT_TRUE(gCtx.loadHold.enabled());
 TEST_ASSERT_FALSE(gCtx.loadHold.adjusting());
 TEST_ASSERT_TRUE(Serial.output.find("EVT,HOLD,DONE")!=std::string::npos);
}
static void test_fk_failure_does_not_fabricate_valid_pose_or_zero_residuals() {
 ready(); command("MOVE 0 0 0");
 gCtx.poseValid=false;
 fakePos[0]+=300; gCtx.bus.syncFeedback();
 abortMove(Event::MOVE_FK_FAIL); drain();
 TEST_ASSERT_TRUE(Serial.output.find("EVT,MOVE,FK_FAIL\r\n")!=std::string::npos);
 TEST_ASSERT_TRUE(Serial.output.find("FK,reference=LAST_VALID,len_err=")!=std::string::npos);
 TEST_ASSERT_TRUE(Serial.output.find("len_err=0.00,0.00,0.00,0.00")==std::string::npos);
}
static void test_start_failure_does_not_override_newer_queued_init() {
 ready(); command("MOVE 0 0 10");
 handleLine("START");
 CmdMsg next; TEST_ASSERT_EQUAL_INT(pdTRUE,xQueueReceive(cmdQueue,&next,0)); handleCmd(next);
 handleLine("INIT"); drain();
 handleLine("ZERO");
 TEST_ASSERT_TRUE(Serial.output.find("ERR,ZERO,MODE")==std::string::npos);
 TEST_ASSERT_EQUAL_INT(pdTRUE,xQueueReceive(cmdQueue,&next,0));
 TEST_ASSERT_EQUAL_INT((int)Cmd::MODE_CHANGE,(int)next.type);
 TEST_ASSERT_EQUAL_INT(pdTRUE,xQueueReceive(cmdQueue,&next,0));
 TEST_ASSERT_EQUAL_INT((int)Cmd::ZERO,(int)next.type);
}
static void test_start_write_failure_never_acknowledges_ready() {
 fakeTorqueOk=false; command("START"); drain();
 TEST_ASSERT_FALSE(gCtx.moveActive);
 TEST_ASSERT_FALSE(gState.yawReady);
 TEST_ASSERT_TRUE(Serial.output.find("ERR,START,WRITE_FAIL")!=std::string::npos);
 TEST_ASSERT_TRUE(Serial.output.find("OK,START")==std::string::npos);
}
static void test_combined_yaw_count_limit_rejects_before_release() {
 ready();
 gState.zeroRef[0]=SERVO_MULTI_MAX_COUNTS-100;
 const int writes=fakeWrites;
 command("MOVE 0 0 270"); drain();
 TEST_ASSERT_EQUAL_INT(writes,fakeWrites);
 TEST_ASSERT_FALSE(gCtx.moveActive);
 TEST_ASSERT_TRUE(gCtx.loadHold.enabled());
 TEST_ASSERT_TRUE(Serial.output.find("OUT_OF_RANGE")!=std::string::npos);
}
static void test_hold_yaw_correction_uses_angular_speed_and_time_budget() {
 ready(); float lengths[4];
 TEST_ASSERT_TRUE(gCtx.yawModel.inverse({0,0,20},lengths));
 for(int i=0;i<4;++i) {
  fakePos[i]=dmath::positionFromCableLength(lengths[i],gState.zeroLen[i],gState.zeroRef[i],SERVO_CABLE_LENGTH_SIGN[i]);
  fakeGoal[i]=fakePos[i]+20;
 }
 gCtx.loadHold.arm(fakePos,fakeGoal);
 for(int i=0;i<12 && gCtx.holdCorrections==0;++i) tick();
 TEST_ASSERT_EQUAL_UINT8(1,gCtx.holdCorrections);
 const uint32_t yawMs=(uint32_t)std::floor(std::fabs(gCtx.pose.yaw-gCtx.holdTarget.yaw)*1000/YAW_MAX_DEG_PER_S);
 TEST_ASSERT_TRUE(gCtx.loadHold.timeoutMs()>=(uint32_t)(yawMs*MOVE_TIMEOUT_FACTOR)*MOVE_TIMEOUT_SCALE);
 // The travel includes the retained preload offset, so bound each channel
 // using its actual commanded distance and the minimum angular duration.
 for(int i=0;i<4;++i) {
  const float countsPerS=std::abs((int)fakeGoal[i]-fakePos[i])*1000.0f/yawMs;
  TEST_ASSERT_TRUE(fakeSpeed[i]<=dmath::speedRegFromCountsPerSecond(countsPerS)+1);
 }
}
static void test_hold_overload_confirmation_blocks_pose_correction() {
 ready(); float lengths[4];
 TEST_ASSERT_TRUE(gCtx.yawModel.inverse({0,0,20},lengths));
 for(int i=0;i<4;++i) {
  fakePos[i]=dmath::positionFromCableLength(lengths[i],gState.zeroLen[i],gState.zeroRef[i],SERVO_CABLE_LENGTH_SIGN[i]);
  fakeLoad[i]=MOVE_LOAD_OVERLOAD;
 }
 gCtx.loadHold.arm(fakePos);
 const int writes=fakeWrites;
 for(int i=0;i<7;++i) tick();
 TEST_ASSERT_EQUAL_INT(writes,fakeWrites);
 TEST_ASSERT_EQUAL_UINT8(0,gCtx.holdCorrections);
 tick(); drain();
 TEST_ASSERT_FALSE(gCtx.loadHold.enabled());
 TEST_ASSERT_TRUE(Serial.output.find("EVT,HOLD,OVERLOAD")!=std::string::npos);
}
static void test_reported_start_counts_complete_with_below_base_model() {
 const int16_t reference[4]={2190,2105,2820,2072};
 const int16_t measured[4]={2319,2230,2948,2202};
 gCtx.model=kin::Model(68.9f,16,95.75f,89);
 gCtx.yawModel=yawkin::Model(gCtx.model);
 gState.zeroed=true;
 float lengths[4]; TEST_ASSERT_TRUE(gCtx.model.inverse(0,0,lengths));
 for(int i=0;i<4;++i) {
  gState.zeroRef[i]=reference[i]; gState.zeroLen[i]=lengths[i]; fakePos[i]=measured[i];
 }
 command("START"); for(int i=0;i<12;++i) tick(); drain();
 TEST_ASSERT_TRUE(gState.yawReady);
 TEST_ASSERT_TRUE(gCtx.poseValid);
 TEST_ASSERT_TRUE(Serial.output.find("OK,START")!=std::string::npos);
 TEST_ASSERT_TRUE(Serial.output.find("FK_FAIL")==std::string::npos);
}
static void test_invalid_geometry_rejected_before_start_or_zero() {
 gCtx.model=kin::Model(68.9f,16,89,89);
 gCtx.yawModel=yawkin::Model(gCtx.model);
 gState.zeroed=true; // stale reference cannot bypass geometry check
 const int writes=fakeWrites;
 command("START"); drain();
 TEST_ASSERT_EQUAL_INT(writes,fakeWrites);
 TEST_ASSERT_FALSE(gCtx.moveActive);
 TEST_ASSERT_TRUE(Serial.output.find("ERR,START,INVALID_GEOMETRY")!=std::string::npos);
 command("ZERO"); drain();
 TEST_ASSERT_TRUE(Serial.output.find("ERR,ZERO,INVALID_GEOMETRY")!=std::string::npos);
}
static void test_start_accepts_common_shortening_after_settle_and_load_check() {
 // Synthetic common bias matching the scale of the reported LAST_VALID errors.
 // The log does not include the active ZERO, so this is not a full log replay.
 for(int i=0;i<4;++i) {
  fakePos[i]=gState.zeroRef[i]+(int16_t)std::lround(2.14f*K_COUNTS_PER_MM);
  fakeLoad[i]=MOVE_LOAD_TENSION;
 }
 command("START"); drain();
 TEST_ASSERT_TRUE(Serial.output.find("OK,START")==std::string::npos);
 for(int i=0;i<12;++i) tick(); drain();
 TEST_ASSERT_TRUE_MESSAGE(gState.yawReady,Serial.output.c_str());
 TEST_ASSERT_TRUE(gCtx.poseValid);
 TEST_ASSERT_FLOAT_WITHIN(0.001f,0,gState.yaw);
 TEST_ASSERT_TRUE(Serial.output.find("OK,START")!=std::string::npos);
}
static void test_start_still_rejects_bias_outside_new_fk_window() {
 for(int i=0;i<4;++i) {
  fakePos[i]=gState.zeroRef[i]+(int16_t)std::lround(4.2f*K_COUNTS_PER_MM);
  fakeLoad[i]=MOVE_LOAD_TENSION;
 }
 command("START"); for(int i=0;i<12;++i) tick(); drain();
 TEST_ASSERT_FALSE(gState.yawReady);
 TEST_ASSERT_FALSE(gCtx.poseValid);
 TEST_ASSERT_TRUE(Serial.output.find("ERR,START,FK_FAIL")!=std::string::npos);
 TEST_ASSERT_TRUE(Serial.output.find("OK,START")==std::string::npos);
}
static void test_pose_acceptance_relaxes_xy_and_yaw_but_remains_bounded() {
 TEST_ASSERT_TRUE(poseClose({3,-3,3},{0,0,0}));
 TEST_ASSERT_TRUE(poseClose({FWD_KIN_TOL_MM,-FWD_KIN_TOL_MM,YAW_DONE_TOL_DEG},{0,0,0}));
 TEST_ASSERT_TRUE(poseClose({-FWD_KIN_TOL_MM,FWD_KIN_TOL_MM,-YAW_DONE_TOL_DEG},{0,0,0}));
 for(float sign : {-1.0f,1.0f}) {
  TEST_ASSERT_FALSE(poseClose({sign*(FWD_KIN_TOL_MM+0.01f),0,0},{0,0,0}));
  TEST_ASSERT_FALSE(poseClose({0,sign*(FWD_KIN_TOL_MM+0.01f),0},{0,0,0}));
  TEST_ASSERT_FALSE(poseClose({0,0,sign*(YAW_DONE_TOL_DEG+0.01f)},{0,0,0}));
 }
}
static void test_jog_accepts_four_counts_but_waits_outside_window() {
 command("JOG 1 100");
 fakePos[0]=fakeGoal[0]-JOG_DONE_TOL_COUNTS-1;
 gCtx.bus.syncFeedback(); advanceJog();
 TEST_ASSERT_TRUE(gCtx.jogActive);
 fakePos[0]=fakeGoal[0]-4;
 gCtx.bus.syncFeedback(); advanceJog();
 TEST_ASSERT_FALSE(gCtx.jogActive);
}
int main() {
 UNITY_BEGIN();
 RUN_TEST(test_start_ack_waits_for_settled_full_tension);
 RUN_TEST(test_start_already_loaded_still_waits_for_settle);
 RUN_TEST(test_start_40_tightens_then_zeros_only_after_70);
 RUN_TEST(test_move_not_ready_does_not_release_any_cable);
 RUN_TEST(test_pure_yaw_direction_and_absolute_repeat);
 RUN_TEST(test_full_540_degree_move_has_540_degree_time_budget);
 RUN_TEST(test_stop_and_hold_never_reset_yaw_origin);
 RUN_TEST(test_start_failure_stop_and_timeout_never_ack_success);
 RUN_TEST(test_failed_zero_preserves_reference);
 RUN_TEST(test_tension_overload_is_confirmed_and_aborts_start);
 RUN_TEST(test_busy_start_cannot_reset_active_move);
 RUN_TEST(test_mixed_pose_roundtrip_and_new_zero);
 RUN_TEST(test_feedback_loss_aborts_start_without_zero);
 RUN_TEST(test_background_tightening_keeps_yaw_reference_and_target);
 RUN_TEST(test_correction_preserves_loaded_error_and_finishes_at_pose);
 RUN_TEST(test_hold_correction_accepts_loaded_position_error);
 RUN_TEST(test_fk_failure_does_not_fabricate_valid_pose_or_zero_residuals);
 RUN_TEST(test_start_failure_does_not_override_newer_queued_init);
 RUN_TEST(test_start_write_failure_never_acknowledges_ready);
 RUN_TEST(test_combined_yaw_count_limit_rejects_before_release);
 RUN_TEST(test_hold_yaw_correction_uses_angular_speed_and_time_budget);
 RUN_TEST(test_hold_overload_confirmation_blocks_pose_correction);
 RUN_TEST(test_reported_start_counts_complete_with_below_base_model);
 RUN_TEST(test_invalid_geometry_rejected_before_start_or_zero);
 RUN_TEST(test_start_accepts_common_shortening_after_settle_and_load_check);
 RUN_TEST(test_start_still_rejects_bias_outside_new_fk_window);
 RUN_TEST(test_pose_acceptance_relaxes_xy_and_yaw_but_remains_bounded);
 RUN_TEST(test_jog_accepts_four_counts_but_waits_outside_window);
 return UNITY_END();
}

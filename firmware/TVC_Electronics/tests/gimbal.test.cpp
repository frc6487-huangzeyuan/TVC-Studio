#include "../GimbalControl.h"
#include "../bench_config.h"
#include <cstdio>
#include <cstdlib>
static int checks=0;
void expect(bool ok,const char *message){++checks;if(!ok){std::fprintf(stderr,"FAIL %s\n",message);std::exit(1);}}
bool near(float a,float b,float tolerance=.001f){return std::fabs(a-b)<tolerance;}
GimbalConfig config(){return {{1,0,0},{1,0,0},15,3,.03f,180,1,1,10,50000};}
int main(){
  float mount[3][3],gravity[3]={0,1,0};
  expect(buildUprightMount(gravity,mount),"vertical PCB mounting can be calibrated");
  for(int row=0;row<3;++row){float v=0;for(int c=0;c<3;++c)v+=mount[row][c]*gravity[c];expect(near(v,row==2?1:0),"stationary upright gravity maps to body +Z");}
  expect(near(mount[0][2],1)&&near(mount[1][0],1),"outward PCB normal defines X and a right-handed Y");
  gravity[0]=0;gravity[1]=0;gravity[2]=1;
  expect(!buildUprightMount(gravity,mount),"horizontal PCB contradicts the required mounting reference");
  // 同一 PCB、同面同向的 IMU 必须把相同传感器向量映射到相同机体分量。
  // 已知传感器重力为 +Y 时，朝外法线为传感器 +Z，水平切向为传感器 +X。
  gravity[0]=0;gravity[1]=1;gravity[2]=0;
  const float golden[3][3]={{0,0,1},{1,0,0},{0,1,0}};
  const float sensorPlusX[3]={0,0,1};
  const float sensorPlusY[3]={1,0,0};
  expect(near(controlMountYawDeg(SOURCE_IMU1),0)&&near(controlMountYawDeg(SOURCE_IMU2),0),"both IMUs use zero mounting yaw");
  for(int source=SOURCE_IMU1;source<=SOURCE_IMU2;++source){
    expect(buildUprightMount(gravity,mount,controlMountYawDeg(source)),"each source uses its own yaw mounting angle");
    for(int row=0;row<3;++row)for(int col=0;col<3;++col)
      expect(near(mount[row][col],golden[row][col]),"mounting matrix preserves the unrotated horizontal axes");
    for(int row=0;row<3;++row)for(int other=0;other<3;++other){
      float dot=0;for(int col=0;col<3;++col)dot+=mount[row][col]*mount[other][col];
      expect(near(dot,row==other?1:0),"mounting remains orthonormal after yaw correction");
    }
    for(int row=0;row<3;++row){
      float bx=0,by=0,vertical=0;
      for(int col=0;col<3;++col){bx+=mount[row][col]*sensorPlusX[col];by+=mount[row][col]*sensorPlusY[col];vertical+=mount[row][col]*gravity[col];}
      expect(near(bx,row==0?1:0)&&near(by,row==1?1:0),"identical raw X/Y test vectors map identically for both IMUs");
      expect(near(vertical,row==2?1:0),"yaw correction preserves upright gravity and total tilt");
    }
  }
  expect(!buildUprightMount(gravity,mount,NAN)&&!buildUprightMount(gravity,mount,181),"invalid mounting yaw is rejected");
  const float upright[3]={0,0,1};
  const float tilts[4][3]={{-.259f,0,.966f},{.309f,0,.951f},{0,-.342f,.940f},{0,.208f,.978f}};
  float tiltAxes[4][3],outward[3];
  for(int direction=0;direction<4;++direction)
    expect(guidedMountOutward(upright,tilts[direction],direction,tiltAxes[direction]),"each guided tilt has a valid magnitude");
  expect(combineGuidedMountDirections(tiltAxes,outward)&&near(outward[0],1)&&near(outward[1],0)&&near(outward[2],0),
         "four different tilt magnitudes reconstruct the same +X");
  guidedMountOutward(upright,tilts[0],1,tiltAxes[1]);
  expect(!combineGuidedMountDirections(tiltAxes,outward),"repeating +X for the -X capture is rejected");
  guidedMountOutward(upright,tilts[1],1,tiltAxes[1]);
  guidedMountOutward(upright,tilts[3],2,tiltAxes[2]);
  guidedMountOutward(upright,tilts[2],3,tiltAxes[3]);
  expect(!combineGuidedMountDirections(tiltAxes,outward),"swapping the Y pair contradicts the X pair");
  AttitudeMatrix r={{{0,-1,0},{1,0,0},{0,0,1}}};float x,y;
  expect(gimbalLean(r,x,y)&&near(x,0)&&near(y,0),"upright lean remains zero at arbitrary yaw");
  r={{{.8660254f,0,.5f},{0,1,0},{-.5f,0,.8660254f}}};
  expect(gimbalLean(r,x,y)&&near(x,0)&&near(y,30,.001f),"physical X/Y labels are swapped at the tilt source");
  for(float angle : {-180.f,-120.f,-90.f,-60.1f,60.1f,90.f,120.f,180.f}){
    const float rad=angle*.0174532925199433f;
    r={{{std::cos(rad),0,std::sin(rad)},{0,1,0},{-std::sin(rad),0,std::cos(rad)}}};
    expect(gimbalLean(r,x,y)&&std::isfinite(x)&&std::isfinite(y),"finite attitude beyond 60 degrees no longer trips the tilt stop");
  }
  r.m[2][0]=NAN;expect(!gimbalLean(r,x,y),"nonfinite attitude is still rejected");
  r.m[2][0]=0;r.m[2][2]=INFINITY;expect(!gimbalLean(r,x,y),"infinite attitude is still rejected");
  for(int degrees=-180;degrees<=180;++degrees){
    float rad=degrees*.0174532925199433f,az,el;
    GimbalPid::vectorToAngles(10*std::cos(rad),10*std::sin(rad),359,180,az,el);
    float phi=(az-180)*.0174532925199433f;
    expect(az>=0&&az<=360&&el>=120&&el<=150,"all quadrants respect finite servo travel");
    expect(near((el-135)*std::cos(phi),10*std::cos(rad),.002f)&&near((el-135)*std::sin(phi),10*std::sin(rad),.002f),"equivalent azimuth and signed elevation preserve the requested vector");
  }
  float az,el;GimbalPid::vectorToAngles(0,0,287,180,az,el);
  expect(near(az,287)&&near(el,135),"zero correction centers elevation without rotating undefined azimuth");
  expect(GimbalPid::angleToUs(180,0)==1500&&GimbalPid::angleToUs(135,1)==1500,"different servo ranges share a 1500us center");
  expect(GimbalPid::angleToUs(360,0)==2500&&GimbalPid::angleToUs(270,1)==2500,"full scale maps correctly for each servo");
  GimbalPid pid(config());int actual[2]={1500,1500},target[2]={1500,1500};
  expect(pid.update(1000000,10,0,actual,target)==GimbalPid::WAITING,"first sample primes without a D kick");
  expect(pid.update(1010000,10,0,actual,target)==GimbalPid::UPDATED,"new primary sample drives control");
  expect(target[0]==1500&&target[1]==1490,"opposite tilt uses signed elevation rather than an unnecessary 180 degree turn");
  const auto terms=pid.x().terms();
  expect(pid.update(1010000,-20,20,actual,target)==GimbalPid::WAITING&&near(terms.output,pid.x().terms().output),"duplicate samples do not integrate or differentiate");
  expect(pid.update(1100000,0,0,actual,target)==GimbalPid::INVALID,"unknown sampling gaps are rejected");
  pid.reset();expect(pid.update(9000000,0,-10,actual,target)==GimbalPid::WAITING,"reset clears old sample time");
  expect(pid.update(9010000,0,-10,actual,target)==GimbalPid::UPDATED&&target[0]>1500&&target[1]>1500&&target[1]<=1503,
         "perpendicular correction uses only the small next-command heading component");
  actual[0]=GimbalPid::angleToUs(220,0);
  actual[1]=GimbalPid::angleToUs(135+10*std::sin(40*.0174532925199433f),1);
  expect(pid.update(9020000,0,-10,actual,target)==GimbalPid::UPDATED&&target[0]>actual[0]&&target[1]>actual[1]&&pid.limited(),
         "turning azimuth projects onto its next bounded command and inhibits integration");
  pid.reset();actual[1]=1500;
  pid.update(9000000,0,10,actual,target);
  expect(pid.update(9010000,0,10,actual,target)==GimbalPid::UPDATED&&target[0]>actual[0]&&target[1]<1500,
         "mirrored vector uses negative elevation while azimuth keeps rotating toward an equivalent solution");
  {
    GimbalPid targeted(config());
    int at[2]={1500,1500},goal[2]={1500,1500};
    expect(targeted.updateTargeted(1000000,10,-5,0,0,at,goal)==GimbalPid::WAITING,
           "targeted control primes without a derivative kick");
    expect(targeted.updateTargeted(1010000,10,-5,0,0,at,goal)==GimbalPid::UPDATED,
           "targeted control updates both axes");
    expect(near(targeted.x().terms().error,10)&&near(targeted.y().terms().error,-5),
           "target tilt drives error as target minus physical X/Y measurement");
    targeted.reset();
    expect(targeted.updateTargeted(2000000,10,-5,10,-5,at,goal)==GimbalPid::WAITING,
           "target-equal measurement primes at rest");
    expect(targeted.updateTargeted(2010000,10,-5,10,-5,at,goal)==GimbalPid::UPDATED&&
           near(targeted.x().terms().output,0)&&near(targeted.y().terms().output,0)&&
           goal[0]==1500&&goal[1]==1500,
           "reaching the requested X/Y tilt produces zero correction");
    expect(targeted.updateTargeted(2020000,NAN,0,0,0,at,goal)==GimbalPid::INVALID,
           "nonfinite target tilt is rejected");
    expect(targeted.updateTargeted(2020000,10.01f,0,0,0,at,goal)==GimbalPid::INVALID&&
           targeted.updateTargeted(2020000,0,-10.01f,0,0,at,goal)==GimbalPid::INVALID,
           "angle PID target tilt is limited to +/-10 degrees on each axis");
    targeted.reset();
    expect(targeted.updateTargeted(3000000,10,-10,0,0,at,goal)==GimbalPid::WAITING&&
           targeted.updateTargeted(3010000,10,-10,0,0,at,goal)==GimbalPid::UPDATED,
           "target tilt boundaries at +/-10 degrees remain accepted");
    GimbalPid jump(config());int ja[2]={1500,1500},jg[2]={1500,1500};
    expect(jump.updateTargeted(1000000,0,0,0,0,ja,jg)==GimbalPid::WAITING,
           "target jump setup primes at zero");
    for(int i=1;i<=5;++i){
      expect(jump.updateTargeted(1000000+i*10000,0,0,0,0,ja,jg)==GimbalPid::UPDATED,
             "zero target hold updates");
      ja[0]=jg[0];ja[1]=jg[1];
    }
    const float integralBefore=jump.x().terms().i;
    expect(jump.updateTargeted(1060000,8,-6,0,0,ja,jg)==GimbalPid::UPDATED,
           "changing target without reset updates the existing PID state");
    expect(near(jump.x().terms().error,8)&&near(jump.y().terms().error,-6)&&
           near(jump.x().terms().d,0)&&near(jump.y().terms().d,0)&&
           near(jump.x().terms().i,integralBefore),
           "target step changes error without a derivative kick or integral reset");
  }
  auto c=config();c.x.ki=.5f;GimbalPid integral(c);actual[0]=actual[1]=1500;
  for(int i=0;i<1000;++i){integral.update(1000000+10000*i,50,50,actual,target);for(int k=0;k<2;++k)actual[k]=target[k];}
  expect(std::fabs(integral.x().terms().i)<.3f&&std::fabs(integral.y().terms().i)<.3f,"vector saturation and slew inhibit integral windup");
  c=config();c.signX=0;expect(!GimbalPid(c).configurationValid(),"invalid direction is rejected");
  c=config();c.limit=90;expect(!GimbalPid(c).configurationValid(),"unreviewed large deflection is rejected");
  // Check the PCB defaults through both startup and the running control path.
  c=config();c.azimuthZero=GIMBAL_AZIMUTH_ZERO_DEG;c.signX=GIMBAL_VECTOR_X_SIGN;c.signY=GIMBAL_VECTOR_Y_SIGN;c.stepUs=SERVO_SLEW_US_PER_TICK;
  float vx,vy;GimbalPid::initialVector(c,2,3,vx,vy);
  expect(near(vx,-2)&&near(vy,3),"original per-axis servo signs remain after fixing the swapped axis labels");
  auto suction=c;suction.thrustSign=-1;float intakeX,intakeY;
  GimbalPid::initialVector(suction,2,3,intakeX,intakeY);
  expect(near(intakeX,-vx)&&near(intakeY,-vy),"intake thrust mirrors the ordinary PID correction vector");
  GimbalPid pcbPid(c);actual[0]=actual[1]=1500;
  for(int i=0;i<500;++i){expect(pcbPid.update(1000000+10000*i,2,3,actual,target)!=GimbalPid::INVALID,"PCB direction update remains valid");for(int k=0;k<2;++k)actual[k]=target[k];}
  az=GimbalPid::usToAngle(actual[0],0);el=GimbalPid::usToAngle(actual[1],1);
  float direction=(az-c.azimuthZero)*.0174532925199433f;
  expect(near((el-135)*std::cos(direction),-2,.2f)&&near((el-135)*std::sin(direction),3,.2f),"running PWM maps to the same corrected X/Y vector as startup");
  expect(GIMBAL_DISPLAY_X_SIGN==1&&GIMBAL_DISPLAY_Y_SIGN==1,
         "Studio uses the swapped physical X/Y coordinate without another inversion");
  {
    // 竖直附近的小向量绕零旋转时保持方位；超过进入阈值后才重新选解。
    auto balance=config();
    balance.x={1,0,0};balance.y={1,0,0};
    balance.travel={{1500,ELEVATION_MIN_US},{2500,ELEVATION_MAX_US},true};
    GimbalPid held(balance);
    int actualHeld[2]={GimbalPid::angleToUs(300,0),GimbalPid::angleToUs(135,1)};
    int targetHeld[2]={actualHeld[0],actualHeld[1]};
    held.update(1000000,0,0,actualHeld,targetHeld);
    for(int tenth=0;tenth<360;tenth+=10) {
      const float angle=tenth*.1f*.0174532925199433f;
      held.update(1010000+uint64_t(tenth/10)*10000,.9f*std::cos(angle),.9f*std::sin(angle),actualHeld,targetHeld);
      actualHeld[0]=targetHeld[0];actualHeld[1]=targetHeld[1];
      expect(targetHeld[0]==GimbalPid::angleToUs(300,0),"small near-balance vectors hold azimuth");
    }
    held.update(1370000,1.2f,0,actualHeld,targetHeld);
    expect(targetHeld[0]!=GimbalPid::angleToUs(300,0),"a vector above 1 degree engages direction tracking");
    actualHeld[0]=targetHeld[0];actualHeld[1]=targetHeld[1];
    held.update(1380000,.4f,0,actualHeld,targetHeld);
    expect(targetHeld[0]==actualHeld[0],"the 0.5 degree release stops direction noise");
  }
  {
    auto cfg=config();
    cfg.limit=50;cfg.stepUs=25;cfg.x={1,.01f,0};
    GimbalPid limited(cfg);
    int sent[2]={1500,ELEVATION_MAX_US},goal[2]={sent[0],sent[1]};
    for(uint64_t t=10000;t<=3000000;t+=10000) {
      expect(limited.update(t,-26,0,sent,goal)!=GimbalPid::INVALID,"valid position-limited PID sample");
      sent[0]=goal[0];sent[1]=goal[1];
    }
    expect(limited.limited()&&sent[1]==ELEVATION_MAX_US,"physical elevation saturation reported");
    expect(limited.x().terms().i<.01f,"integration stops into physical saturation");

    cfg=config();cfg.x={.6f,0,0};cfg.trim[0]=2;
    GimbalPid trim(cfg);
    int atCenter[2]={1500,1500};
    trim.update(10000,0,0,atCenter,goal);
    expect(trim.update(20000,0,0,atCenter,goal)==GimbalPid::UPDATED&&goal[1]>1500,
           "measured trim works at zero attitude error");
  }
  {
    auto c=config();c.x={.6f,0,.12f};c.y=c.x;c.stepUs=25;
    int sent[2]={1500,1500},goal[2]={1500,1500};
    GimbalPid small(c);
    small.update(10000,.5f,0,sent,goal);
    small.update(20000,.5f,0,sent,goal);
    expect(goal[0]==1500&&goal[1]<1500,"small P demand holds azimuth but retains restoring elevation");
    GimbalPid braking(c);
    braking.update(10000,-.2f,0,sent,goal);
    braking.update(20000,0,0,sent,goal);
    expect(braking.x().terms().d<-.5f&&goal[1]<1500,
           "crossing the target preserves small derivative braking instead of centering elevation");
    c.trim[0]=.3f;
    GimbalPid trim(c);
    trim.update(10000,0,0,sent,goal);trim.update(20000,0,0,sent,goal);
    expect(goal[1]>1500,"sub-degree measured trim survives the direction hysteresis");
    // 残差需变回 PID 坐标；喷气、吸气下饱和积分都不能继续向外增长。
    for(float thrustSign : {-1.f,1.f}) {
      c=config();c.x={0,.2f,0};c.y={0,0,0};c.thrustSign=thrustSign;
      c.travel={{1500,1500},{1500,1500},true};
      GimbalPid blocked(c);
      for(int tick=1;tick<=1000;++tick)blocked.update(tick*10000,-1,0,sent,goal);
      expect(std::fabs(blocked.x().terms().i)<.09f,"both thrust directions stop integral growth into blocked travel");
    }
  }
  std::printf("PASS %d gimbal geometry and PID checks; no physical hardware used.\n",checks);
}

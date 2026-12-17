// 单独导出验证，设备回读仍由 native-control 的 epoch/遥测等待确认。
export const reachableDefaults={mode:0,inertia_x:0,inertia_y:0,disturbance_limit_nm:0,observer_ms:150,horizon_ms:120,servo_ms:60,motor_ms:80,servo_speed_dps:180};
export function validateReachable(settings){
  const r=(k,lo,hi)=>Number.isFinite(settings[k])&&settings[k]>=lo&&settings[k]<=hi;
  if(!Number.isInteger(settings.mode)||settings.mode<0||settings.mode>2||
      !r('inertia_x',settings.mode?1e-6:0,100)||!r('inertia_y',settings.mode?1e-6:0,100)||
      !r('disturbance_limit_nm',settings.mode?1e-6:0,1000)||!r('observer_ms',30,500)||
      !r('horizon_ms',40,240)||settings.horizon_ms%10!==0||!r('servo_ms',10,500)||
      !r('motor_ms',10,500)||!r('servo_speed_dps',1,720))
    throw Error('实验参数无效：启用需要正的实测惯量与扰动限幅；预测时长为 40～240 ms 的 10 ms 整数倍');
  return Object.fromEntries(Object.keys(reachableDefaults).map(k=>[k,settings[k]]));
}

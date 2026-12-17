import assert from 'node:assert/strict';
import {reachableDefaults,validateReachable} from '../app/device_console/reachable-settings.mjs';
assert.deepEqual(validateReachable(reachableDefaults),reachableDefaults);
const valid={...reachableDefaults,mode:2,inertia_x:.02,inertia_y:.03,disturbance_limit_nm:.2};
assert.deepEqual(validateReachable(valid),valid);
for(const fields of [{mode:3},{mode:true},{mode:2.5},{inertia_x:0},{inertia_y:NaN},{horizon_ms:123},{observer_ms:1},{servo_speed_dps:0},{disturbance_limit_nm:-1}])
  assert.throws(()=>validateReachable({...valid,...fields}));
console.log('PASS disabled defaults, required inertia, finite values, modes and discrete prediction horizon');

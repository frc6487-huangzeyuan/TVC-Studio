export type BodyName='outer_frame'|'rocket_body'|'azimuth_stage'|'thrust_unit';
export type Triple=[number,number,number];
export type BodyOverride={mass_kg?:number;inertia_kg_m2?:Triple;cg_offset_mm?:Triple};
export type HardwareMassKey='motor'|'pitch_servo'|'azimuth_servo'|'cg_servo';
export type HardwareMasses=Partial<Record<HardwareMassKey,number|null>>;
export type ThrustPoint={rpm:number;thrust_n:number};
export type Config={target_x_deg?:number;target_y_deg?:number;duration_s:number;initial_x_deg:number;initial_y_deg:number;initial_azimuth_deg:number;initial_elevation_deg:number;control_law:'pid'|'model';model_accel_limit_dps2:number;kp_x:number;ki_x:number;kd_x:number;kp_y:number;ki_y:number;kd_y:number;trim_x_deg:number;trim_y_deg:number;cg_compensation_enabled:boolean;cg_comp_gain:number;cg_comp_limit_deg:number;cg_comp_deadband_deg:number;cg_comp_leak_per_s:number;cg_comp_rate_limit_dps:number;correction_limit_deg:number;slew_us:number;throttle_pct:number;throttle_mode:'fixed'|'tilt_rate';throttle_tilt_gain:number;throttle_rate_gain:number;throttle_max_pct:number;throttle_deadband_deg:number;throttle_ramp_pct_s:number;max_thrust_n:number;motor_tau_s:number;servo_tau_s:number;servo_torque_nm:number;servo_speed_deg_s:number;bearing_damping:number;mass_scale:number;cg_offset_mm:number;gyro_noise_dps:number;accel_noise_g:number;latency_ms:number;drop_pct:number;imu_height_mm:number;azimuth_trim_deg:number;neural_policy_id?:string|null;use_truth:boolean;realtime:boolean;seed:number;thrust_mode:'quadratic'|'rpm_curve';max_rpm:number;thrust_curve:ThrustPoint[];body_overrides:Partial<Record<BodyName,BodyOverride>>;hardware_masses_g?:HardwareMasses};
export type BodyPreview={name:BodyName;mass_kg:number;inertia_kg_m2:Triple;com_world:Triple;com_body_mm:Triple;inertia_quaternion:number[]};
export type HardwarePreview={key:HardwareMassKey;label:string;default_mass_g:number;component_count:number;bodies:BodyName[]};
export type ParameterPreview={bodies:BodyPreview[];total_mass_kg:number;com_world:Triple;com_body_mm:Triple;hardware:HardwarePreview[];frame:Pick<Frame,'pose'|'thrust'>;curve:ThrustPoint[]};
export type Pose={name:string;position:number[];quaternion:number[]};
export type CompensationState={enabled:boolean;active:boolean;gain:number;limit_deg:number;deadband_deg:number;leak_per_s:number;rate_limit_dps:number;estimate_deg:[number,number]};
export type CgEstimate={available?:boolean;valid?:boolean;frozen?:boolean;calibrated?:boolean;x_mm?:number|null;y_mm?:number|null;window_s?:number;reason?:string;detail?:string;state?:string;source?:string;updated_at?:string};
export type Frame={target_x?:number;target_y?:number;target_error_tilt?:number;control_law?:'pid'|'model';compensation?:CompensationState;comp_estimate_deg?:[number,number];cg_estimate?:CgEstimate;firmware_state?:{firmware_config?:{compensation?:CompensationState}};kind:string;status:string;time:number;pose:Pose[];x:number;y:number;tilt?:number;est_x:number;est_y:number;pwm:number[];servo_deg:number[];thrust:number;rpm?:number;throttle:number;pid:number[];limited:boolean;age_ms:number;rtf:number;samples:number;gyro:number[];accel:number[];thrust_origin?:number[];thrust_direction?:number[];run_id?:string;message?:string;summary?:Summary};
export type Build={id:string;fingerprint:string;files:{file:string;sha256:string}[];seconds:number;scope:string;adapter:string;compiled_at:string;log:string;project_path:string};
export type Project={path:string;name:string;files:{path:string;bytes:number}[];file_count:number;adapter:string|null;firmware:string;scope:string;supported:boolean};
export type Summary={target_x_deg?:number;target_y_deg?:number;target_active?:boolean;actual_final_tilt_deg?:number;id:string;status:string;message:string;duration_s:number;sample_count:number;peak_tilt_deg:number|null;rms_tilt_deg:number|null;final_tilt_deg:number|null;settling_time_s:number|null;limited_pct:number;created_at:string;controller:string;scope:string;mass_calibrated:boolean;seed:number;preparation?:{status:string;duration_s:number;release_servo_deg?:number[]}|null};
export function chartSample(f:Frame):Sample{
 return {
  time:f.time,target_x:f.target_x,target_y:f.target_y,x:f.x,y:f.y,est_x:f.est_x,est_y:f.est_y,thrust:f.thrust,
  azimuth:f.servo_deg?.[0],elevation:f.servo_deg?.[1]-135,p:f.pid?.[0],i:f.pid?.[1],d:f.pid?.[2]
 };
}
export type Sample={time:number;x:number;y:number;est_x:number;est_y:number;thrust:number;[key:string]:unknown};

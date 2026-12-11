%% BUILD_CONVEYOR_COMPLETE.M
% Final Production Script: Conveyor Fault Detection, Equivalent RC
% Capacitive Discharge Safety Circuit, and Interactive Top-Level Dashboard.

clear; clc;

%% 1. Operating Parameters & Equivalent RC Constants
Ts = 0.01;
StopTime = 30;

% Nominal Operating Setpoints
normalSpeed       = 1000;  % RPM
normalVibration   = 0.20;  % g
normalTemperature = 40;    % deg C

% Injected Abnormality Setpoints
faultSpeed        = 700;   % RPM (Under-speed fault)
faultVibration    = 0.80;  % g   (Severe bearing defect)
faultTemperature  = 85;    % deg C (Critical overheating)

% Thresholds for Fault Identification
speedMin          = 850;   % RPM
speedMax          = 1150;  % RPM
vibWarningThresh  = 0.40;  % g
vibFaultThresh    = 0.50;  % g
vibCritThresh     = 0.80;  % g
tempWarnThresh    = 60;    % deg C
tempFaultThresh   = 70;    % deg C
tempCritThresh    = 85;    % deg C

% RC Capacitive Circuit Parameters: tau = R * C
R_eq   = 10e3;             % Equivalent resistance (10 kOhm)
C_eq   = 470e-6;           % Equivalent capacitance (470 uF)
tau_RC = R_eq * C_eq;      % Time constant tau = 4.70 seconds

modelName = 'Conveyor_Fault_Detection';

if bdIsLoaded(modelName)
    close_system(modelName, 0);
end

new_system(modelName);
open_system(modelName);

set_param(modelName, 'StopTime', num2str(StopTime));
set_param(modelName, 'Solver', 'ode45');

%% 2. Root-Level Fault Injection Switches
% Speed Selection
add_block('simulink/Sources/Constant', [modelName '/Const_NormSpeed'], ...
    'Value', 'normalSpeed', 'Position', [40, 60, 95, 80]);
add_block('simulink/Sources/Constant', [modelName '/Const_FaultSpeed'], ...
    'Value', 'faultSpeed', 'Position', [40, 100, 95, 120]);
add_block('simulink/Signal Routing/Manual Switch', [modelName '/Switch_SpeedFault'], ...
    'Position', [140, 70, 175, 110]);

% Vibration Selection
add_block('simulink/Sources/Constant', [modelName '/Const_NormVib'], ...
    'Value', 'normalVibration', 'Position', [40, 160, 95, 180]);
add_block('simulink/Sources/Constant', [modelName '/Const_FaultVib'], ...
    'Value', 'faultVibration', 'Position', [40, 200, 95, 220]);
add_block('simulink/Signal Routing/Manual Switch', [modelName '/Switch_VibFault'], ...
    'Position', [140, 170, 175, 210]);

% Temperature Selection
add_block('simulink/Sources/Constant', [modelName '/Const_NormTemp'], ...
    'Value', 'normalTemperature', 'Position', [40, 260, 95, 280]);
add_block('simulink/Sources/Constant', [modelName '/Const_FaultTemp'], ...
    'Value', 'faultTemperature', 'Position', [40, 300, 95, 320]);
add_block('simulink/Signal Routing/Manual Switch', [modelName '/Switch_TempFault'], ...
    'Position', [140, 270, 175, 310]);

add_line(modelName, 'Const_NormSpeed/1', 'Switch_SpeedFault/1');
add_line(modelName, 'Const_FaultSpeed/1', 'Switch_SpeedFault/2');

add_line(modelName, 'Const_NormVib/1', 'Switch_VibFault/1');
add_line(modelName, 'Const_FaultVib/1', 'Switch_VibFault/2');

add_line(modelName, 'Const_NormTemp/1', 'Switch_TempFault/1');
add_line(modelName, 'Const_FaultTemp/1', 'Switch_TempFault/2');

%% 3. Sensor Conditioning Subsystem
subSensors = [modelName '/Sensor_Conditioning'];
add_block('simulink/Ports & Subsystems/Subsystem', subSensors, 'Position', [230, 60, 350, 320]);
delete_line(subSensors, 'In1/1', 'Out1/1');
delete_block([subSensors '/In1']);
delete_block([subSensors '/Out1']);

% Speed Branch
add_block('simulink/Ports & Subsystems/In1', [subSensors '/In_Speed'], 'Position', [30, 40, 60, 60]);
add_block('simulink/Sources/Sine Wave', [subSensors '/Sine_Spd'], 'Amplitude', '15', 'Frequency', '0.5', 'Position', [30, 80, 70, 100]);
add_block('simulink/Math Operations/Sum', [subSensors '/Sum_Spd'], 'Inputs', '++', 'Position', [110, 45, 130, 75]);
add_block('simulink/Ports & Subsystems/Out1', [subSensors '/Out_Speed'], 'Position', [180, 50, 210, 70]);
add_line(subSensors, 'In_Speed/1', 'Sum_Spd/1');
add_line(subSensors, 'Sine_Spd/1', 'Sum_Spd/2');
add_line(subSensors, 'Sum_Spd/1', 'Out_Speed/1');

% Vibration Branch
add_block('simulink/Ports & Subsystems/In1', [subSensors '/In_Vib'], 'Position', [30, 130, 60, 150]);
add_block('simulink/Sources/Sine Wave', [subSensors '/Sine_Vib'], 'Amplitude', '0.04', 'Frequency', '5', 'Position', [30, 170, 70, 190]);
add_block('simulink/Math Operations/Sum', [subSensors '/Sum_Vib'], 'Inputs', '++', 'Position', [110, 135, 130, 165]);
add_block('simulink/Ports & Subsystems/Out1', [subSensors '/Out_Vib'], 'Position', [180, 140, 210, 160]);
add_line(subSensors, 'In_Vib/1', 'Sum_Vib/1');
add_line(subSensors, 'Sine_Vib/1', 'Sum_Vib/2');
add_line(subSensors, 'Sum_Vib/1', 'Out_Vib/1');

% Temperature Branch
add_block('simulink/Ports & Subsystems/In1', [subSensors '/In_Temp'], 'Position', [30, 220, 60, 240]);
add_block('simulink/Sources/Sine Wave', [subSensors '/Sine_Temp'], 'Amplitude', '1.5', 'Frequency', '0.2', 'Position', [30, 260, 70, 280]);
add_block('simulink/Math Operations/Sum', [subSensors '/Sum_Temp'], 'Inputs', '++', 'Position', [110, 225, 130, 255]);
add_block('simulink/Ports & Subsystems/Out1', [subSensors '/Out_Temp'], 'Position', [180, 230, 210, 250]);
add_line(subSensors, 'In_Temp/1', 'Sum_Temp/1');
add_line(subSensors, 'Sine_Temp/1', 'Sum_Temp/2');
add_line(subSensors, 'Sum_Temp/1', 'Out_Temp/1');

add_line(modelName, 'Switch_SpeedFault/1', 'Sensor_Conditioning/1');
add_line(modelName, 'Switch_VibFault/1', 'Sensor_Conditioning/2');
add_line(modelName, 'Switch_TempFault/1', 'Sensor_Conditioning/3');

%% 4. Defect Detection & Fault Severity Classifier (Fixed Speed Hierarchy)
subClassifier = [modelName '/Defect_Severity_Classifier'];
add_block('simulink/Ports & Subsystems/Subsystem', subClassifier, 'Position', [410, 130, 580, 250]);
delete_line(subClassifier, 'In1/1', 'Out1/1');
delete_block([subClassifier '/In1']);
delete_block([subClassifier '/Out1']);

add_block('simulink/Ports & Subsystems/In1', [subClassifier '/Speed_In'], 'Position', [30, 40, 60, 60]);
add_block('simulink/Ports & Subsystems/In1', [subClassifier '/Vib_In'], 'Position', [30, 130, 60, 150]);
add_block('simulink/Ports & Subsystems/In1', [subClassifier '/Temp_In'], 'Position', [30, 220, 60, 240]);

% Constants
add_block('simulink/Sources/Constant', [subClassifier '/Lim_CritVib'], 'Value', 'vibCritThresh', 'Position', [100, 100, 140, 120]);
add_block('simulink/Sources/Constant', [subClassifier '/Lim_CritTemp'], 'Value', 'tempCritThresh', 'Position', [100, 260, 140, 280]);
add_block('simulink/Sources/Constant', [subClassifier '/Lim_FaultVib'], 'Value', 'vibFaultThresh', 'Position', [100, 140, 140, 160]);
add_block('simulink/Sources/Constant', [subClassifier '/Lim_FaultTemp'], 'Value', 'tempFaultThresh', 'Position', [100, 290, 140, 310]);
add_block('simulink/Sources/Constant', [subClassifier '/Lim_WarnVib'], 'Value', 'vibWarningThresh', 'Position', [100, 175, 140, 195]);
add_block('simulink/Sources/Constant', [subClassifier '/Lim_WarnTemp'], 'Value', 'tempWarnThresh', 'Position', [100, 325, 140, 345]);
add_block('simulink/Sources/Constant', [subClassifier '/Lim_SpdMin'], 'Value', 'speedMin', 'Position', [100, 30, 140, 50]);
add_block('simulink/Sources/Constant', [subClassifier '/Lim_SpdMax'], 'Value', 'speedMax', 'Position', [100, 65, 140, 85]);

% Speed Boundary Checking
add_block('simulink/Logic and Bit Operations/Relational Operator', [subClassifier '/Rel_SpdMin'], 'Operator', '<', 'Position', [170, 32, 200, 58]);
add_block('simulink/Logic and Bit Operations/Relational Operator', [subClassifier '/Rel_SpdMax'], 'Operator', '>', 'Position', [170, 67, 200, 93]);
add_block('simulink/Logic and Bit Operations/Logical Operator', [subClassifier '/Log_SpdFault'], 'Operator', 'OR', 'Inputs', '2', 'Position', [230, 47, 260, 78]);

add_line(subClassifier, 'Speed_In/1', 'Rel_SpdMin/1');
add_line(subClassifier, 'Lim_SpdMin/1', 'Rel_SpdMin/2');
add_line(subClassifier, 'Speed_In/1', 'Rel_SpdMax/1');
add_line(subClassifier, 'Lim_SpdMax/1', 'Rel_SpdMax/2');
add_line(subClassifier, 'Rel_SpdMin/1', 'Log_SpdFault/1');
add_line(subClassifier, 'Rel_SpdMax/1', 'Log_SpdFault/2');

% Critical Defect Check (Severity 3)
add_block('simulink/Logic and Bit Operations/Relational Operator', [subClassifier '/Rel_CritVib'], 'Operator', '>', 'Position', [170, 117, 200, 143]);
add_block('simulink/Logic and Bit Operations/Relational Operator', [subClassifier '/Rel_CritTemp'], 'Operator', '>', 'Position', [170, 242, 200, 268]);
add_block('simulink/Logic and Bit Operations/Logical Operator', [subClassifier '/Log_Crit'], 'Operator', 'OR', 'Inputs', '2', 'Position', [250, 160, 280, 195]);

add_line(subClassifier, 'Vib_In/1', 'Rel_CritVib/1');
add_line(subClassifier, 'Lim_CritVib/1', 'Rel_CritVib/2');
add_line(subClassifier, 'Temp_In/1', 'Rel_CritTemp/1');
add_line(subClassifier, 'Lim_CritTemp/1', 'Rel_CritTemp/2');
add_line(subClassifier, 'Rel_CritVib/1', 'Log_Crit/1');
add_line(subClassifier, 'Rel_CritTemp/1', 'Log_Crit/2');

% Standard Fault Defect Check (Severity 2) -> Explicitly incorporates Speed Defect
add_block('simulink/Logic and Bit Operations/Relational Operator', [subClassifier '/Rel_FaultVib'], 'Operator', '>', 'Position', [170, 147, 200, 173]);
add_block('simulink/Logic and Bit Operations/Relational Operator', [subClassifier '/Rel_FaultTemp'], 'Operator', '>', 'Position', [170, 277, 200, 303]);
add_block('simulink/Logic and Bit Operations/Logical Operator', [subClassifier '/Log_Fault'], 'Operator', 'OR', 'Inputs', '3', 'Position', [320, 90, 350, 130]);

add_line(subClassifier, 'Log_SpdFault/1', 'Log_Fault/1');
add_line(subClassifier, 'Vib_In/1', 'Rel_FaultVib/1');
add_line(subClassifier, 'Lim_FaultVib/1', 'Rel_FaultVib/2');
add_line(subClassifier, 'Temp_In/1', 'Rel_FaultTemp/1');
add_line(subClassifier, 'Lim_FaultTemp/1', 'Rel_FaultTemp/2');
add_line(subClassifier, 'Rel_FaultVib/1', 'Log_Fault/2');
add_line(subClassifier, 'Rel_FaultTemp/1', 'Log_Fault/3');

% Warning Defect Check (Severity 1)
add_block('simulink/Logic and Bit Operations/Relational Operator', [subClassifier '/Rel_WarnVib'], 'Operator', '>', 'Position', [170, 177, 200, 203]);
add_block('simulink/Logic and Bit Operations/Relational Operator', [subClassifier '/Rel_WarnTemp'], 'Operator', '>', 'Position', [170, 312, 200, 338]);
add_block('simulink/Logic and Bit Operations/Logical Operator', [subClassifier '/Log_Warn'], 'Operator', 'OR', 'Inputs', '2', 'Position', [250, 220, 280, 255]);

add_line(subClassifier, 'Vib_In/1', 'Rel_WarnVib/1');
add_line(subClassifier, 'Lim_WarnVib/1', 'Rel_WarnVib/2');
add_line(subClassifier, 'Temp_In/1', 'Rel_WarnTemp/1');
add_line(subClassifier, 'Lim_WarnTemp/1', 'Rel_WarnTemp/2');
add_line(subClassifier, 'Rel_WarnVib/1', 'Log_Warn/1');
add_line(subClassifier, 'Rel_WarnTemp/1', 'Log_Warn/2');

% Priority Switch Encoder
add_block('simulink/Sources/Constant', [subClassifier '/Val_0'], 'Value', '0', 'Position', [390, 280, 410, 300]);
add_block('simulink/Sources/Constant', [subClassifier '/Val_1'], 'Value', '1', 'Position', [390, 230, 410, 250]);
add_block('simulink/Sources/Constant', [subClassifier '/Val_2'], 'Value', '2', 'Position', [390, 180, 410, 200]);
add_block('simulink/Sources/Constant', [subClassifier '/Val_3'], 'Value', '3', 'Position', [390, 130, 410, 150]);

add_block('simulink/Signal Routing/Switch', [subClassifier '/Sw_Warn'], 'Threshold', '0.5', 'Position', [450, 240, 480, 270]);
add_block('simulink/Signal Routing/Switch', [subClassifier '/Sw_Fault'], 'Threshold', '0.5', 'Position', [520, 190, 550, 220]);
add_block('simulink/Signal Routing/Switch', [subClassifier '/Sw_Crit'], 'Threshold', '0.5', 'Position', [590, 140, 620, 170]);

add_line(subClassifier, 'Log_Warn/1', 'Sw_Warn/2');
add_line(subClassifier, 'Val_1/1', 'Sw_Warn/1');
add_line(subClassifier, 'Val_0/1', 'Sw_Warn/3');

add_line(subClassifier, 'Log_Fault/1', 'Sw_Fault/2');
add_line(subClassifier, 'Val_2/1', 'Sw_Fault/1');
add_line(subClassifier, 'Sw_Warn/1', 'Sw_Fault/3');

add_line(subClassifier, 'Log_Crit/1', 'Sw_Crit/2');
add_line(subClassifier, 'Val_3/1', 'Sw_Crit/1');
add_line(subClassifier, 'Sw_Fault/1', 'Sw_Crit/3');

add_block('simulink/Ports & Subsystems/Out1', [subClassifier '/Severity_Out'], 'Position', [670, 145, 700, 165]);
add_line(subClassifier, 'Sw_Crit/1', 'Severity_Out/1');

add_line(modelName, 'Sensor_Conditioning/1', 'Defect_Severity_Classifier/1');
add_line(modelName, 'Sensor_Conditioning/2', 'Defect_Severity_Classifier/2');
add_line(modelName, 'Sensor_Conditioning/3', 'Defect_Severity_Classifier/3');

%% 5. Alert Indicator Subsystem & Dashboard Outputs
subAlert = [modelName '/Alert_System'];
add_block('simulink/Ports & Subsystems/Subsystem', subAlert, 'Position', [650, 40, 790, 120]);
delete_line(subAlert, 'In1/1', 'Out1/1');
delete_block([subAlert '/In1']);
delete_block([subAlert '/Out1']);

add_block('simulink/Ports & Subsystems/In1', [subAlert '/Severity'], 'Position', [30, 50, 60, 70]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', [subAlert '/Cmp_Warn'], ...
    'const', '1', 'relop', '==', 'Position', [120, 20, 160, 40]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', [subAlert '/Cmp_Fault'], ...
    'const', '2', 'relop', '==', 'Position', [120, 50, 160, 70]);
add_block('simulink/Logic and Bit Operations/Compare To Constant', [subAlert '/Cmp_Crit'], ...
    'const', '3', 'relop', '==', 'Position', [120, 80, 160, 100]);

add_block('simulink/Ports & Subsystems/Out1', [subAlert '/Lamp_Yellow'], 'Position', [220, 20, 250, 40]);
add_block('simulink/Ports & Subsystems/Out1', [subAlert '/Lamp_Orange'], 'Position', [220, 50, 250, 70]);
add_block('simulink/Ports & Subsystems/Out1', [subAlert '/Lamp_Red'], 'Position', [220, 80, 250, 100]);

add_line(subAlert, 'Severity/1', 'Cmp_Warn/1');
add_line(subAlert, 'Severity/1', 'Cmp_Fault/1');
add_line(subAlert, 'Severity/1', 'Cmp_Crit/1');
add_line(subAlert, 'Cmp_Warn/1', 'Lamp_Yellow/1');
add_line(subAlert, 'Cmp_Fault/1', 'Lamp_Orange/1');
add_line(subAlert, 'Cmp_Crit/1', 'Lamp_Red/1');

add_line(modelName, 'Defect_Severity_Classifier/1', 'Alert_System/1');

add_block('simulink/Sinks/Display', [modelName '/Warning_Alert'], 'Position', [830, 35, 890, 55]);
add_block('simulink/Sinks/Display', [modelName '/Fault_Alert'], 'Position', [830, 65, 890, 85]);
add_block('simulink/Sinks/Display', [modelName '/Critical_Alert'], 'Position', [830, 95, 890, 115]);

add_line(modelName, 'Alert_System/1', 'Warning_Alert/1');
add_line(modelName, 'Alert_System/2', 'Fault_Alert/1');
add_line(modelName, 'Alert_System/3', 'Critical_Alert/1');

%% 6. Capacitive Discharge Equivalent Controller (Starts Immediately at 1000 RPM)
subDegradation = [modelName '/Capacitive_Safety_Controller'];
add_block('simulink/Ports & Subsystems/Subsystem', subDegradation, 'Position', [650, 160, 820, 260]);
delete_line(subDegradation, 'In1/1', 'Out1/1');
delete_block([subDegradation '/In1']);
delete_block([subDegradation '/Out1']);

add_block('simulink/Ports & Subsystems/In1', [subDegradation '/Severity'], 'Position', [30, 80, 60, 100]);

% Multistage Target Mapping
add_block('simulink/Sources/Constant', [subDegradation '/Tgt_1000'], 'Value', '1000', 'Position', [90, 20, 130, 40]);
add_block('simulink/Sources/Constant', [subDegradation '/Tgt_900'], 'Value', '900', 'Position', [90, 60, 130, 80]);
add_block('simulink/Sources/Constant', [subDegradation '/Tgt_600'], 'Value', '600', 'Position', [90, 100, 130, 120]);
add_block('simulink/Sources/Constant', [subDegradation '/Tgt_400'], 'Value', '400', 'Position', [90, 140, 130, 160]);

add_block('simulink/Signal Routing/Multiport Switch', [subDegradation '/Severity_Lookup'], ...
    'Inputs', '4', 'DataPortOrder', 'Zero-based contiguous', 'Position', [180, 40, 220, 120]);

add_line(subDegradation, 'Severity/1', 'Severity_Lookup/1');
add_line(subDegradation, 'Tgt_1000/1', 'Severity_Lookup/2');
add_line(subDegradation, 'Tgt_900/1', 'Severity_Lookup/3');
add_line(subDegradation, 'Tgt_600/1', 'Severity_Lookup/4');
add_line(subDegradation, 'Tgt_400/1', 'Severity_Lookup/5');

% Continuous First-Order Equivalent RC Differential Loop:
% dVc/dt = (1 / tau_RC) * (V_target - Vc)
% InitialCondition = 1000 eliminates startup transient!
add_block('simulink/Math Operations/Sum', [subDegradation '/Sum_RC_Diff'], ...
    'Inputs', '+-', 'Position', [270, 72, 295, 103]);
add_block('simulink/Math Operations/Gain', [subDegradation '/Gain_InvTau'], ...
    'Gain', sprintf('%f', 1/tau_RC), 'Position', [335, 75, 395, 105]);
add_block('simulink/Continuous/Integrator', [subDegradation '/Capacitor_Voltage_Vc'], ...
    'InitialCondition', '1000', 'Position', [435, 75, 470, 105]);

add_line(subDegradation, 'Severity_Lookup/1', 'Sum_RC_Diff/1');
add_line(subDegradation, 'Sum_RC_Diff/1', 'Gain_InvTau/1');
add_line(subDegradation, 'Gain_InvTau/1', 'Capacitor_Voltage_Vc/1');
% RC negative state feedback
add_line(subDegradation, 'Capacitor_Voltage_Vc/1', 'Sum_RC_Diff/2');

add_block('simulink/Discontinuities/Saturation', [subDegradation '/Speed_Clamp'], ...
    'UpperLimit', '1000', 'LowerLimit', '400', 'Position', [515, 75, 550, 105]);
add_block('simulink/Ports & Subsystems/Out1', [subDegradation '/Commanded_Speed'], ...
    'Position', [590, 80, 620, 100]);

add_line(subDegradation, 'Capacitor_Voltage_Vc/1', 'Speed_Clamp/1');
add_line(subDegradation, 'Speed_Clamp/1', 'Commanded_Speed/1');

add_line(modelName, 'Defect_Severity_Classifier/1', 'Capacitive_Safety_Controller/1');

%% 7. Conveyor Motor Dynamics Subsystem
subMotor = [modelName '/Conveyor_Motor'];
add_block('simulink/Ports & Subsystems/Subsystem', subMotor, 'Position', [870, 185, 990, 245]);
delete_line(subMotor, 'In1/1', 'Out1/1');
delete_block([subMotor '/In1']);
delete_block([subMotor '/Out1']);

add_block('simulink/Ports & Subsystems/In1', [subMotor '/Speed_Cmd'], 'Position', [30, 40, 60, 60]);
add_block('simulink/Math Operations/Sum', [subMotor '/Sum_MotorErr'], 'Inputs', '+-', 'Position', [100, 42, 125, 73]);
add_block('simulink/Math Operations/Gain', [subMotor '/Motor_Gain_K'], 'Gain', '3', 'Position', [165, 45, 205, 75]);
add_block('simulink/Continuous/Integrator', [subMotor '/Motor_Dynamics'], ...
    'InitialCondition', '1000', 'Position', [245, 45, 280, 75]);
add_block('simulink/Ports & Subsystems/Out1', [subMotor '/Actual_Speed'], 'Position', [350, 50, 380, 70]);

add_line(subMotor, 'Speed_Cmd/1', 'Sum_MotorErr/1');
add_line(subMotor, 'Sum_MotorErr/1', 'Motor_Gain_K/1');
add_line(subMotor, 'Motor_Gain_K/1', 'Motor_Dynamics/1');
add_line(subMotor, 'Motor_Dynamics/1', 'Actual_Speed/1');
add_line(subMotor, 'Motor_Dynamics/1', 'Sum_MotorErr/2');

add_line(modelName, 'Capacitive_Safety_Controller/1', 'Conveyor_Motor/1');

%% 8. Telemetry Displays & Dashboard Comparison Scope
add_block('simulink/Sinks/Display', [modelName '/Disp_Speed'], 'Position', [410, 20, 480, 40]);
add_block('simulink/Sinks/Display', [modelName '/Disp_Vib'], 'Position', [410, 50, 480, 70]);
add_block('simulink/Sinks/Display', [modelName '/Disp_Temp'], 'Position', [410, 80, 480, 100]);
add_block('simulink/Sinks/Display', [modelName '/Disp_Severity'], 'Position', [650, 280, 730, 310]);
add_block('simulink/Sinks/Display', [modelName '/Disp_ConveyorRPM'], 'Position', [1040, 150, 1110, 180]);

add_line(modelName, 'Sensor_Conditioning/1', 'Disp_Speed/1');
add_line(modelName, 'Sensor_Conditioning/2', 'Disp_Vib/1');
add_line(modelName, 'Sensor_Conditioning/3', 'Disp_Temp/1');
add_line(modelName, 'Defect_Severity_Classifier/1', 'Disp_Severity/1');
add_line(modelName, 'Conveyor_Motor/1', 'Disp_ConveyorRPM/1');

add_block('simulink/Signal Routing/Mux', [modelName '/Mux_Telemetry'], 'Inputs', '3', 'Position', [1050, 220, 1055, 290]);
add_block('simulink/Sinks/Scope', [modelName '/Conveyor_Dashboard_Scope'], 'Position', [1085, 240, 1120, 270]);

add_line(modelName, 'Capacitive_Safety_Controller/1', 'Mux_Telemetry/1');
add_line(modelName, 'Conveyor_Motor/1', 'Mux_Telemetry/2');
add_line(modelName, 'Defect_Severity_Classifier/1', 'Mux_Telemetry/3');
add_line(modelName, 'Mux_Telemetry/1', 'Conveyor_Dashboard_Scope/1');

save_system(modelName);
fprintf('\n===================================================================\n');
fprintf('  BUILD COMPLETE: Conveyor_Fault_Detection.slx ready to run.\n');
fprintf('===================================================================\n');
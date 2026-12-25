% Provisional interface. Run this file from the MATLAB base workspace.
driverData = load(fullfile(fileparts(mfilename('fullpath')), 'driver_inputs.mat'));
driverStopTime = driverData.t(end);
driverSteering = timeseries(driverData.steering_deg, driverData.t, 'Name', 'driverSteering');
driverThrottle = timeseries(driverData.throttle, driverData.t, 'Name', 'driverThrottle');
driverBrake = timeseries(driverData.brake, driverData.t, 'Name', 'driverBrake');
driverSteering.DataInfo.Units = 'deg';
driverThrottle.DataInfo.Units = '1';
driverBrake.DataInfo.Units = '1';
driverThrottle = setinterpmethod(driverThrottle, 'zoh');
driverBrake = setinterpmethod(driverBrake, 'zoh');
driverSteeringRad = timeseries(deg2rad(driverData.steering_deg), driverData.t, 'Name', 'driverSteeringRad');
driverSteeringRad.DataInfo.Units = 'rad';

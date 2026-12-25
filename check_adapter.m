files = dir(fullfile(pwd,'runs','*','driver_inputs.m'));
assert(numel(files)>=3)
for idx=1:numel(files)
    run(fullfile(files(idx).folder,files(idx).name))
    assert(isequal(driverSteering.Time,driverData.t))
    assert(isequal(driverSteering.Data,driverData.steering_deg))
    assert(isequal(driverThrottle.Data,driverData.throttle))
    assert(isequal(driverBrake.Data,driverData.brake))
    assert(strcmp(driverSteering.DataInfo.Units,'deg'))
    assert(strcmp(driverThrottle.DataInfo.Units,'1') && strcmp(driverBrake.DataInfo.Units,'1'))
    assert(driverStopTime==driverData.t(end))
    assert(isequal(driverSteeringRad.Data,deg2rad(driverData.steering_deg)))
    assert(strcmp(driverSteeringRad.DataInfo.Units,'rad'))
    disp(driverStopTime)
end


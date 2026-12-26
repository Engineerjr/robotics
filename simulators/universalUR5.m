robot = loadrobot("universalUR5e", DataFormat="row", Gravity=[0 0 -9.81]);
showdetails(robot)                      % lists body and joint names

q0 = homeConfiguration(robot);
q1 = deg2rad([0 -90 90 -90 -90 0]);     % tool-down pose

figure
show(robot, q0, Visuals="on", PreservePlot=false);
axis([-1 1 -1 1 -0.2 1.2]); view(135,25); hold on

for s = linspace(0, 1, 100)
    show(robot, q0 + s*(q1-q0), PreservePlot=false, FastUpdate=true);
    drawnow
end

T = getTransform(robot, q1, "tool0")    % tool pose relative to the base
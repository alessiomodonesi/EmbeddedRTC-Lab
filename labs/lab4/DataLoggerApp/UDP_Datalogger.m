%%
% Riccardo Antonello (riccardo.antonello@unipd.it)
%
% December 05, 2025
%
% Dept. of Information Engineering, University of Padova
%

%   start UDP datalogger with specified input arguments
localUdpPort = 2000;
remoteUdpPort = 9090;
remoteIpAddress = "192.168.4.1";
packetSpec = {'2*single', '2*single', '2*single', '1*single'};
baudRate = 115200;

%   configure scopes
plotsGridSize = [4, 1];
plotsContentList = [ ...
    1, 1, 1; ...    %   format: scope id, signal id, component id
    1, 1, 2; ...    %
    2, 2, 1; ...    %
    2, 2, 2; ...    %
    3, 3, 1; ...    %
    3, 3, 2; ...    %
    4, 4, 1;];      %

udpDataLoggerApp( ...
    "LocalUdpPort", localUdpPort, ...
    "RemoteUdpPort", remoteUdpPort, ...
    "RemoteIpAddress", remoteIpAddress, ...
    "enableStartStopCmds", true, ...
    "PacketSpec", packetSpec, ...
    "txStartCmd", 65, ...
    "txStopCmd", 66, ...
    "enableCOBS", true, ...
    "enableNullTerminator", true, ...
    "bufferSize", 20000, ... % samples sents with 100 Hz => 200 seconds of samples = 3 min 20 s
    "txSampleTime", 0.01, ...
    "enableLogToWorkspace", true, ...
    "enableSaveOnExit", true, ...
    "varName", "data", ...
    "plotsGridSize", plotsGridSize, ...
    "plotsContentList", plotsContentList, ...
    "plotsDuration", 5, ...
    "plotsRefreshRatio", 8);

% retrieve and save the motor measurements with:
%{
    % After clicking Save to workspace:
    assert(data.size > 0, 'No samples acquired');
    t  = data.time - data.time(1);
    w1 = data.signals{1}(1,:);        % wheel 1 speed [rad/s]
    w2 = data.signals{1}(2,:);        % wheel 2 speed [rad/s]
    u1 = data.signals{2}(1,:);        % motor 1 voltage [V]
    u2 = data.signals{2}(2,:);        % motor 2 voltage [V]
    w1_ref = data.signals{3}(1,:);    % wheel 1 speed reference [rad/s]
    w2_ref = data.signals{3}(2,:);    % wheel 2 speed reference [rad/s]
    s4 = data.signals{4};
    if size(s4,1) == 1                % yaw controller: '1*single'
      yaw_error = s4(1,:);            % e_sl / H [rad]
    else                              % dumb controller: '2*uint8'
      lx_most = s4(1,:);              % leftmost sensor active [0/1]
      rx_most = s4(2,:);              % rightmost sensor active [0/1]
    end
    save('motor_trial01.mat', 'data');









    OLD version
    assert(data.size > 0, 'No samples acquired');
    t = data.time - data.time(1);
    w1 = data.signals{1}(1,:);        % wheel 1 speed [rad/s]
    w2 = data.signals{1}(2,:);        % wheel 2 speed [rad/s]
    u1 = data.signals{2}(1,:);        % motor 1 voltage [V]
    u2 = data.signals{2}(2,:);        % motor 2 voltage [V]
    w1_ref = data.signals{3}(1,:);    % wheel 1 speed reference [rad/s]
    w2_ref = data.signals{3}(2,:);    % wheel 2 speed reference [rad/s]
    yaw_error = data.signals{4}(1,:); % line yaw error [rad]
    save('motor_trial01.mat', 'data');
%}

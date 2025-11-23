clc; clear; close all;

%% ==== 1. Load Track Library ====
tracks = trackData();
trackNames = fieldnames(tracks);

fprintf('Available Tracks:\n');
for i = 1:numel(trackNames)
    fprintf('%d. %s (Length: %.1f m, Turns: %d)\n', ...
        i, tracks.(trackNames{i}).name, tracks.(trackNames{i}).length, tracks.(trackNames{i}).numTurns);
end

choice = input('\nSelect a track by number: ');
while choice < 1 || choice > numel(trackNames)
    choice = input('Invalid choice, select again: ');
end
track = tracks.(trackNames{choice});

fprintf('\nSelected Track: %s\n', track.name);
fprintf('Reference Lap Time: %.2f s\n\n', track.referenceTime);

%% ==== 2. Car Parameters (User Input) ====
car.mass        = input('Enter car mass [kg]: ');
car.power       = input('Enter engine power [W]: ');
car.dragCoeff   = input('Enter drag coefficient Cd: ');
car.frontalArea = input('Enter frontal area [m^2]: ');
car.clCoeff     = abs(input('Enter lift coefficient Cl (for downforce): '));
car.tyreMu      = input('Enter tyre grip coefficient: ');

rho = 1.225; % air density

%% ==== 3. Quasi-Steady Lap Simulation ====
lapTime = 0;
for i = 1:length(track.segments)
    seg = track.segments(i);
    L   = seg.length;
    R   = seg.radius;   % radius = inf for straights

    % Max cornering speed (friction + downforce)
    if isfinite(R)
        Fz = car.mass*9.81 + 0.5*rho*car.clCoeff*car.frontalArea*(50^2); % assume at ~50 m/s
        vmax_corner = sqrt((car.tyreMu*Fz*R) / car.mass);
    else
        vmax_corner = inf;
    end

    % Power-limited straight-line acceleration (very simplified)
    vmax_power = (2*car.power / (rho*car.dragCoeff*car.frontalArea))^(1/3);

    % Segment velocity = minimum of the limits
    v = 0.8 * min(vmax_corner, vmax_power);

    % Segment time
    segTime = L / max(v,1); % avoid div by zero
    lapTime = lapTime + segTime;
end

%% ==== 4. Results ====
fprintf('\n=== Simulation Results ===\n');
fprintf('Track: %s\n', track.name);
fprintf('Simulated Lap Time: %.2f s\n', lapTime);
fprintf('Reference Lap Time: %.2f s\n', track.referenceTime);
fprintf('Error vs Reference: %.2f %%\n', ...
    (lapTime - track.referenceTime)/track.referenceTime*100);

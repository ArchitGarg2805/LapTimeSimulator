function [total_time, results] = simulateLapBasic(car, track)
    % Quasi-steady lap time simulator
    % track format: { 'type', length [m], radius [m] }

    rho = 1.225; % Air density [kg/m^3]
    g   = 9.81;  % Gravity [m/s^2]
    nSeg = size(track,1);

    %% Helper functions
    dragForce = @(v) 0.5*rho*car.Cd*car.A*v.^2;
    downforce = @(v) 0.5*rho*car.Cl*car.A*v.^2;

    %% Preallocate
    seg_time = zeros(nSeg,1);
    seg_v_in  = zeros(nSeg,1);
    seg_v_out = zeros(nSeg,1);

    %% Forward pass
  % ---------- Forward Pass ----------
numSegments = length(segments);
for i = 1:numSegments
    type = segments(i).type;
    length_seg = segments(i).length;

    if i == 1
        v_prev = 0; % Start speed
    else
        v_prev = speeds(i-1);
    end

    if strcmp(type, 'corner')
        % Grip-limited cornering speed (with downforce effect)
        v_corner = sqrt( ...
            (car.mu * g * segments(i).radius) / ...
            (1 - ((car.Cl * 0.5 * rho * car.frontal_area * (v_prev^2)) / (car.mass * g))) ...
        );
        speeds(i) = min(v_corner, car.top_speed);
    else
        % Straight: accelerate using average acceleration across the segment
        accel = @(v) (car.power ./ max(v, 1)) ./ car.mass ...
                   - (0.5 * rho * car.Cd * car.frontal_area .* v.^2) ./ car.mass;

        v_possible = sqrt(v_prev^2 + 2 * mean(accel([v_prev, car.top_speed])) * length_seg);
        speeds(i) = min(v_possible, car.top_speed);
    end
end
    % ---------- Backward Pass ----------
for i = numSegments-1:-1:1
    length_seg = segments(i).length;
    v_next = speeds(i+1);

    if strcmp(segments(i).type, 'corner')
        v_corner = sqrt( ...
            (car.mu * g * segments(i).radius) / ...
            (1 - ((car.Cl * 0.5 * rho * car.frontal_area * (v_next^2)) / (car.mass * g))) ...
        );
        v_corner = min(v_corner, car.top_speed);
        speeds(i) = min(speeds(i), v_corner);
    else
        % Brake limit: subtract braking distance effect
        v_prev_allowed = sqrt(max(v_next^2 - 2 * (car.brake_G * g) * length_seg, 0));
        speeds(i) = min(speeds(i), v_prev_allowed);
    end
end

    %% Final time calculation
    total_time = 0;
    for i = 1:nSeg
        L = track{i,2};
        vi = seg_v_in(i);
        vf = seg_v_out(i);
        a  = (vf^2 - vi^2) / (2*L);
        if abs(a) < 1e-3
            t_seg = L / max(vi, 0.1);
        else
            t_seg = (vf - vi) / a;
        end
        seg_time(i) = abs(t_seg);
        total_time = total_time + seg_time(i);
        if i < nSeg
            seg_v_in(i+1) = seg_v_out(i);
        end
    end

    %% Output table
    results = table((1:nSeg)', track(:,1), seg_v_in, seg_v_out, seg_time, ...
        'VariableNames', {'Segment','Type','V_in','V_out','Time'});
end

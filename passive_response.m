%% passive_response.m - Passive response (Fa = 0) of the quarter-car model to the road bump

clear; close all; clc;

model1;                                  % shared model
bump_road;                               % shared road bump: must create t and zr

t  = t(:);  zr = zr(:);                  % make sure they are column vectors
h  = max(zr);                            % bump height [m]
t0 = t(find(zr > 0, 1));                 % bump start time [s]

%% Passive simulation: actuator force set to zero
Fa = zeros(size(t));
[y, ~, x] = lsim(plant, [Fa zr], t);     % y = outputs, x = states

travel = y(:,1);                         % suspension travel zs - zu [m]
acc    = y(:,2);                         % body acceleration [m/s^2]
dFt    = y(:,3);                         % dynamic tyre load [N]
zs     = x(:,1);                         % body displacement [m]
zu     = x(:,3);                         % wheel displacement [m]

%% Performance metrics
g          = 9.81;
acc_peak   = max(abs(acc));
travel_max = max(abs(travel));
dFt_peak   = max(abs(dFt));
Ft_min     = (ms + mu)*g + min(dFt);     % minimum total tyre load [N]
i_set      = find(abs(acc) > 0.05*acc_peak, 1, 'last');
t_settle   = t(i_set) - t0;              % settling time after the bump (5 % band) [s]

fprintf('--- Passive suspension, bump %.0f cm ---\n', h*100);
fprintf('Peak body acceleration    : %.2f m/s^2\n', acc_peak);
fprintf('Max suspension travel     : %.1f mm (limit %.0f mm)\n', travel_max*1000, tmax*1000);
fprintf('Peak dynamic tyre load    : %.0f N\n', dFt_peak);
fprintf('Min total tyre load       : %.0f N (must stay > 0)\n', Ft_min);
fprintf('Settling time (5 %% band)  : %.2f s after the bump\n', t_settle);

%% Natural frequencies and damping ratios of the passive system
fprintf('\n--- Poles of the passive system ---\n');
damp(A)

%% Figure 1: displacements of road, body and wheel
figure('Name', 'Passive response - displacements');
plot(t, zr*100, 'k--', t, zs*100, t, zu*100, 'LineWidth', 1.3);
grid on; xlim([0 3]);
xlabel('Time [s]'); ylabel('Displacement [cm]');
legend('Road z_r', 'Body z_s', 'Wheel z_u');
title('Passive suspension: response to a 5 cm bump');

%% Figure 2: the three performance outputs
figure('Name', 'Passive response - performance outputs');
subplot(3,1,1);
plot(t, acc, 'LineWidth', 1.2); grid on; xlim([0 3]);
ylabel('a_s [m/s^2]'); title('Body acceleration (ride comfort)');

subplot(3,1,2);
plot(t, travel*1000, 'LineWidth', 1.2); grid on; xlim([0 3]); hold on;
yline( tmax*1000, 'r--'); yline(-tmax*1000, 'r--');
ylabel('Travel [mm]'); title('Suspension travel (limit \pm80 mm)');

subplot(3,1,3);
plot(t, dFt, 'LineWidth', 1.2); grid on; xlim([0 3]);
xlabel('Time [s]'); ylabel('\DeltaF_t [N]'); title('Dynamic tyre load (road holding)');

%% Save results for the comparison with the controllers
passive = struct('t', t, 'zr', zr, 'travel', travel, 'acc', acc, 'dFt', dFt, ...
                 'acc_peak', acc_peak, 'travel_max', travel_max, ...
                 'dFt_peak', dFt_peak, 't_settle', t_settle);
save('passive_results.mat', 'passive');
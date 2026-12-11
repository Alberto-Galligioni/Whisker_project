%% WHISKER_MULTI_LIVE_MULTISAVE  (like whisker_multi_live, but with full logging so a video can be reconstructed later)
% Two whiskers (two neighbouring sensors) in REAL TIME from the serial port: direction
% of the stimulus on each whisker + speed of the object parallel to the line
% joining the two sensors (Speed_input // Distance).
%
% SERIAL: every line must contain 4 numbers  ->  S1 S2 (sensor A)  S3 S4 (sensor B)
%
% BEFORE STARTING (guided calibration, instructions shown at the top of the window):
%   0) zero:        keep the whiskers STILL for calibSec seconds (baseline and noise).
%   1) choice:      "stimulate the whisker you want to call WHISKER 1": the one you
%                   stimulate becomes whisker 1 (the base), the other is whisker 2.
%   2) directions:  for whisker 1 "stimulate NORTH" and "stimulate EAST", then the
%                   same for whisker 2 (calibReps strokes per direction).
%                   From the strokes the script works out, for each whisker, how the
%                   two channels combine into (North, East): it works even if the
%                   sensor is mounted rotated, swapped or mirrored.
%   Then the real measurement starts.
%
% DISTANCE: at start-up the script asks on the keyboard for the position of WHISKER 2
%   relative to WHISKER 1 (the base), as a vector  North;East;Up  in cm.
%     10;0;0     -> whisker 2 is 10 cm North of whisker 1
%     10;-10;10  -> North-West (10 cm North, 10 cm West) and 10 cm higher
%   (a single number = distance towards North)
%
% SPEED: for every stimulus the peak is detected on each whisker (with
%   interpolation between samples) and   Speed_input = |Distance| / (t2 - t1)
%     > 0 : the object moves from whisker 1 towards whisker 2 (along +Distance)
%     < 0 : the object moves from whisker 2 towards whisker 1
%   If |t2 - t1| < |Distance| / vMax (i.e. speed > vMax) the two peaks are
%   considered SIMULTANEOUS: an object so large that it hits both together.
%
% TEST WITHOUT HARDWARE: source = 'simulated' generates two fake sensors, randomly
%   mounted (rotated/swapped/mirrored), and a simulated "operator" that performs the
%   calibration strokes by itself; then it produces stimuli with known speeds and
%   prints the ground truth.
%
% Buttons: "Recalibrate zero" (baseline) and "Recalibrate directions" (redoes steps 1-2).
%
% LOGGING (to reconstruct a video later: camera + signals + compasses)
%   At every start it creates, in logFolder, 5 files with the same base name
%   whisker_multi_<date_time>_...  and writes them IN CHUNKS every logFlushSec seconds,
%   so nothing is lost even if MATLAB stops or Ctrl+C is pressed:
%     _data.csv         all samples from the beginning (zero and calibration included):
%                       t_s, raw S1..S4, North/East/amplitude/direction of W1 and W2,
%                       d1..d4 (deviation from the baseline), phase (0 zero | 1 direction
%                       calibration | 2 measurement), step (calibration step)
%     _events.csv       chronology: instructions shown, calibration strokes
%                       (accepted/rejected), matrices, stimuli, impacts, ...
%     _speed.csv        one result per impact (Dt, Speed_input, type)
%     _calibration.csv  whisker->sensor map, North/East matrices, thresholds
%     _meta.json        PC clock at t_s = 0, Distance, parameters, source
%   t_s = 0 is the start of the recording (PC clock in _meta.json).

clear; clc; close all;

%% ================== PARAMETERS (edit here) ==================
source   = 'serial';       % 'serial' = real sensors | 'simulated' = synthetic signals
portName = 'COM27';
baudRate = 115200;
serialCols = [1 2 3 4];      % position of S1 S2 S3 S4 (sensor A: S1 S2 | sensor B: S3 S4) in the serial line
signNS = [+1 +1];            % only if doDirCalib = false: North-South sign per whisker (+1 = positive peak is NORTH)
signEW = [+1 +1];            % only if doDirCalib = false: East-West sign per whisker (+1 = positive peak is EAST)

doDirCalib   = true;         % true = guided direction calibration before starting
calibReps    = 2;            % strokes per direction (NORTH, EAST) and per whisker
calibLobeSec = 0.8;          % [s] after the threshold is crossed, the response peak is searched in this window
calibRestSec = 0.7;          % [s] the whisker must stay at rest this long before the next stroke
calibMinSin  = 0.5;          % NORTH and EAST must differ by at least asin(calibMinSin) = 30 degrees, otherwise the whisker is repeated
calibDomRatio = 2;           % the stimulated whisker must respond at least 2 times more than the other
calibBeep    = true;         % beep at every recorded stroke

askDistance     = true;      % true = asks for Distance on the keyboard
DistanceDefault = [10 0 0];  % [North East Up] in cm (used if askDistance = false or empty input)

vMax    = 100;               % [cm/s] threshold: above this speed the impact is considered SIMULTANEOUS
pairWin = 3.0;               % [s] two peaks are paired if they are closer than this (min. speed = |D|/pairWin)
skewS2  = 0;                 % [s] known acquisition delay of whisker 2, if any (usually 0)

winShow   = 10;              % [s] visible (scrolling) signal window
calibSec  = 3;               % [s] initial zero calibration (whiskers still)
baseWin   = 4;               % [s] baseline = median of the last baseWin seconds ...
baseGuard = 0.5;             % [s] ... excluding the last baseGuard seconds
thrMin    = 0.10;            % minimum "dead zone" threshold of the compass
kNoise    = 8;               % dead zone = max(thrMin, kNoise * sensor noise)
evThrMin  = 0.25;            % minimum amplitude for a peak to count as a stimulus
kEvent    = 20;              % stimulus threshold = max(evThrMin, kEvent * sensor noise)
mergeGap  = 0.6;             % [s] peaks closer than this on the same whisker = same stimulus
trailSec  = 1.5;             % [s] trail of the arrow tip
Rmax      = 1.5;             % full scale of the compasses
yLimMin   = 0.5;             % minimum y-axis limit of the signals (widens automatically)
simRate   = 20;              % [Hz] rate of the simulated signals
simPSimul = 0.25;            % probability that a simulated stimulus is simultaneous

saveLog   = true;
logFlushSec = 2;             % [s] how often data are written to disk
logFolder = 'D:\Alberto_data\Video\Vertical';
if ~isfolder(logFolder), logFolder = pwd; end

numPat   = '[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?';            % a number (also with exponent)
dirNames = {'NORTH', 'EAST'};

%% ================== DISTANCE FROM THE KEYBOARD ==================
fprintf('\nCenter-to-center distance of WHISKER 2 relative to WHISKER 1 (base), in cm.\n');
fprintf('Format  North;East;Up   e.g.  10;0;0  = 10 cm North   |   10;-10;10 = North-West and 10 cm higher\n');
Distance = [];
if askDistance
    while isempty(Distance)
        str = input('Distance [North;East;Up] in cm = ', 's');
        if isempty(strtrim(str))
            Distance = DistanceDefault(:)';
            fprintf('No input: using the default value.\n');
            break;
        end
        if contains(str, ';'), str = strrep(str, ',', '.'); end   % decimal comma
        dv = str2double(regexp(str, numPat, 'match'));
        if numel(dv) == 3 && all(isfinite(dv)) && norm(dv) > 0
            Distance = dv(:)';
        elseif numel(dv) == 1 && isfinite(dv) && dv ~= 0
            Distance = [dv 0 0];
            fprintf('Single number: interpreted as distance towards NORTH -> [%g;0;0]\n', dv);
        else
            fprintf('Invalid format. Examples:  10;0;0   or   10;-10;10\n');
        end
    end
else
    Distance = DistanceDefault(:)';
end
Dn  = norm(Distance);                                    % |Distance| [cm]
hzn = hypot(Distance(1), Distance(2));                   % horizontal component
bearD = mod(atan2d(Distance(2), Distance(1)), 360);      % azimuth of +Distance (0 = North, 90 = East)
partsP = {};  partsN = {};
if hzn / Dn > 0.1
    partsP{end+1} = dirLabel(bearD);   partsN{end+1} = dirLabel(mod(bearD + 180, 360));
end
if Distance(3) / Dn > 0.1
    partsP{end+1} = 'UP';              partsN{end+1} = 'DOWN';
elseif Distance(3) / Dn < -0.1
    partsP{end+1} = 'DOWN';            partsN{end+1} = 'UP';
end
dirPosTxt = strjoin(partsP, ' + ');                      % direction of motion if the speed is positive
dirNegTxt = strjoin(partsN, ' + ');                      % direction of motion if the speed is negative
distTxt = sprintf('Distance = [N %.1f ; E %.1f ; Up %.1f] cm    |D| = %.1f cm', ...
                  Distance(1), Distance(2), Distance(3), Dn);
fprintf('%s\n  speed > 0 = motion towards %s | speed < 0 = motion towards %s\n', distTxt, dirPosTxt, dirNegTxt);
fprintf('  simultaneous if |Dt| < %.0f ms (v > %.0f cm/s)\n\n', 1000 * Dn / vMax, vMax);

%% ================== OPENING THE SERIAL PORT ==================
if strcmp(source, 'serial')
    try
        s = serialport(portName, baudRate);
    catch ME
        fprintf('Cannot open %s: %s\n', portName, ME.message);
        fprintf('Available ports: %s\n', strjoin(serialportlist('available'), ', '));
        error('Close the Tactile Sensor Suite (or any other program using the port) and check portName.');
    end
    configureTerminator(s, 'LF');
    flush(s);
end

%% ================== FIGURE ==================
yLim = yLimMin;
colS = [0.00 0.45 0.74; 0.30 0.75 0.93;                  % whisker 1: North-South, East-West
        0.85 0.33 0.10; 0.93 0.69 0.13];                 % whisker 2: North-South, East-West
colW = [0.00 0.45 0.74; 0.85 0.33 0.10];                 % color of each whisker
scr = get(0, 'ScreenSize');
fig = figure('Name', 'Multi-whisker - direction and speed (LIVE)', 'Color', 'w', 'NumberTitle', 'off', ...
             'DefaultTextInterpreter', 'none', 'DefaultLegendInterpreter', 'none', ...     % "Speed_input" without subscripts
             'Position', [30 40 min(1500, scr(3) - 60) min(940, scr(4) - 100)]);
tl = tiledlayout(fig, 4, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
tl.OuterPosition = [0 0.04 1 0.885];
hBan = annotation(fig, 'textbox', [0.03 0.93 0.94 0.065], 'String', '', 'FontSize', 17, 'FontWeight', 'bold', ...
                  'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', 'FitBoxToText', 'off', ...
                  'BackgroundColor', [1 0.93 0.6], 'EdgeColor', [0.8 0.6 0.0]);

th = linspace(0, 2*pi, 240);
axS = gobjects(1, 2);  hNSl = gobjects(1, 2);  hEWl = gobjects(1, 2);  hNSp = gobjects(1, 2);  hEWp = gobjects(1, 2);
hThS = gobjects(2, 2);
axC = gobjects(1, 2);  hThC = gobjects(1, 2);  hTrail = gobjects(1, 2);  hGhost = gobjects(1, 2);
hArrow = gobjects(1, 2);  hTip = gobjects(1, 2);  hTitC = gobjects(1, 2);

for w = 1:2
    % --- signals of whisker w (North-South and East-West overlaid) ---
    axS(w) = nexttile(tl, 1 + 3*(w-1));  hold(axS(w), 'on');  grid(axS(w), 'on');
    plot(axS(w), [-1e6 1e6], [0 0], 'k-');
    hThS(w, 1) = plot(axS(w), [-1e6 1e6], [ thrMin  thrMin], 'r--');
    hThS(w, 2) = plot(axS(w), [-1e6 1e6], [-thrMin -thrMin], 'r--');
    hNSl(w) = plot(axS(w), NaN, NaN, '-', 'Color', colS(2*w-1, :), 'LineWidth', 1.8);
    hEWl(w) = plot(axS(w), NaN, NaN, '-', 'Color', colS(2*w,   :), 'LineWidth', 1.8);
    hNSp(w) = plot(axS(w), NaN, NaN, 'o', 'MarkerFaceColor', colS(2*w-1, :), 'MarkerEdgeColor', 'k', 'MarkerSize', 7);
    hEWp(w) = plot(axS(w), NaN, NaN, 'o', 'MarkerFaceColor', colS(2*w,   :), 'MarkerEdgeColor', 'k', 'MarkerSize', 7);
    ylim(axS(w), [-yLim yLim]);
    ylabel(axS(w), 'components (North, East)');
    title(axS(w), sprintf('Whisker %d:  North (+N) and East (+E) components', w));
    legend(axS(w), [hNSl(w) hEWl(w)], {'North-South', 'East-West'}, 'Location', 'northwest');

    % --- compass of whisker w ---
    axC(w) = nexttile(tl, 1 + w, [2 1]);  hold(axC(w), 'on');
    fill(axC(w), Rmax*cos(th), Rmax*sin(th), [0.97 0.97 0.97], 'EdgeColor', colW(w, :), 'LineWidth', 2.5);
    plot(axC(w), 0.5*Rmax*cos(th), 0.5*Rmax*sin(th), '-', 'Color', [0.8 0.8 0.8]);
    hThC(w) = plot(axC(w), thrMin*cos(th), thrMin*sin(th), 'r--');
    plot(axC(w), [-Rmax Rmax], [0 0], '-', 'Color', [0.6 0.6 0.6]);
    plot(axC(w), [0 0], [-Rmax Rmax], '-', 'Color', [0.6 0.6 0.6]);
    for a = 45:90:315
        plot(axC(w), [0 Rmax*cosd(a)], [0 Rmax*sind(a)], ':', 'Color', [0.75 0.75 0.75]);
    end
    text(axC(w), 0,  1.13*Rmax, 'NORTH', 'HorizontalAlignment', 'center', 'FontSize', 13, 'FontWeight', 'bold');
    text(axC(w), 0, -1.13*Rmax, 'SOUTH', 'HorizontalAlignment', 'center', 'FontSize', 13, 'FontWeight', 'bold');
    text(axC(w),  1.13*Rmax, 0, 'EAST',  'HorizontalAlignment', 'left',   'FontSize', 13, 'FontWeight', 'bold');
    text(axC(w), -1.13*Rmax, 0, 'WEST',  'HorizontalAlignment', 'right',  'FontSize', 13, 'FontWeight', 'bold');
    hTrail(w) = plot(axC(w), NaN, NaN, '-', 'Color', [0.55 0.55 0.55], 'LineWidth', 1.5);
    hGhost(w) = quiver(axC(w), 0, 0, 0, 0, 'AutoScale', 'off', 'LineWidth', 2, 'MaxHeadSize', 0.5, ...
                       'Color', [0.65 0.65 0.65], 'Visible', 'off');
    hArrow(w) = quiver(axC(w), 0, 0, 0, 0, 'AutoScale', 'off', 'LineWidth', 4, 'MaxHeadSize', 0.6, ...
                       'Color', [0.85 0.10 0.10], 'Visible', 'off');
    hTip(w) = plot(axC(w), NaN, NaN, 'o', 'MarkerFaceColor', [0.85 0.10 0.10], 'MarkerEdgeColor', 'k', 'MarkerSize', 9);
    plot(axC(w), 0, 0, 'k.', 'MarkerSize', 12);
    axis(axC(w), 'equal');
    xlim(axC(w), [-1.45 1.45] * Rmax);
    ylim(axC(w), [-1.3 1.3] * Rmax);
    axis(axC(w), 'off');
    hTitC(w) = title(axC(w), '', 'FontSize', 12, 'FontWeight', 'bold');
end
linkaxes(axS, 'x');

% --- amplitude of the two whiskers (to see the delay between peaks) ---
axMg = nexttile(tl, 7, [2 1]);  hold(axMg, 'on');  grid(axMg, 'on');
hThMg = gobjects(1, 2);  hMg = gobjects(1, 2);  hMgEv = gobjects(1, 2);
for w = 1:2
    hThMg(w) = plot(axMg, [-1e6 1e6], [evThrMin evThrMin], '--', 'Color', colW(w, :));
    hMg(w)   = plot(axMg, NaN, NaN, '-', 'Color', colW(w, :), 'LineWidth', 2);
    hMgEv(w) = plot(axMg, NaN, NaN, 'v', 'MarkerFaceColor', colW(w, :), 'MarkerEdgeColor', 'k', 'MarkerSize', 10);
end
ylim(axMg, [0 yLim]);
ylabel(axMg, 'Amplitude');
xlabel(axMg, 'Time [s]');
title(axMg, 'Amplitude of the two whiskers (triangles = peaks, dashed = stimulus threshold)');
legend(axMg, [hMg(1) hMg(2)], {'Whisker 1 (base)', 'Whisker 2'}, 'Location', 'northwest');
linkaxes([axS axMg], 'x');

% --- speed panel ---
axSp = nexttile(tl, 8, [2 2]);  hold(axSp, 'on');
plot(axSp, [-1.3 1.3], [0.75 0.75], '-', 'Color', [0.65 0.65 0.65], 'LineWidth', 2);
plot(axSp, -1.3, 0.75, 'o', 'MarkerSize', 30, 'MarkerFaceColor', [0.88 0.93 1.00], 'MarkerEdgeColor', colW(1, :), 'LineWidth', 3);
plot(axSp,  1.3, 0.75, 'o', 'MarkerSize', 30, 'MarkerFaceColor', [1.00 0.92 0.88], 'MarkerEdgeColor', colW(2, :), 'LineWidth', 3);
text(axSp, -1.3, 0.75, '1', 'HorizontalAlignment', 'center', 'FontSize', 15, 'FontWeight', 'bold');
text(axSp,  1.3, 0.75, '2', 'HorizontalAlignment', 'center', 'FontSize', 15, 'FontWeight', 'bold');
text(axSp, -1.3, 0.35, 'Whisker 1 (base)', 'HorizontalAlignment', 'center', 'FontSize', 11);
text(axSp,  1.3, 0.35, 'Whisker 2',        'HorizontalAlignment', 'center', 'FontSize', 11);
text(axSp, 0, 1.02, distTxt, 'HorizontalAlignment', 'center', 'FontSize', 11, 'Color', [0.25 0.25 0.25]);
hSpArr  = quiver(axSp, -0.9, 1.40, 1.8, 0, 'AutoScale', 'off', 'LineWidth', 5, 'MaxHeadSize', 0.5, ...
                 'Color', [0.05 0.50 0.15], 'Visible', 'off');
hSpBand = plot(axSp, [-1.9 1.9], [1.40 1.40], '-', 'LineWidth', 12, 'Color', [0.95 0.60 0.10], 'Visible', 'off');
hSpV    = text(axSp, 0, -0.02, 'waiting for a stimulus...', 'HorizontalAlignment', 'center', ...
               'FontSize', 20, 'FontWeight', 'bold', 'Color', [0.5 0.5 0.5]);
hSpSub  = text(axSp, 0, -0.42, '', 'HorizontalAlignment', 'center', 'FontSize', 12);
hSpHist = text(axSp, -2.35, -0.80, '', 'HorizontalAlignment', 'left', 'VerticalAlignment', 'top', ...
               'FontSize', 11, 'FontName', 'Courier New', 'Color', [0.3 0.3 0.3]);
xlim(axSp, [-2.4 2.4]);  ylim(axSp, [-1.6 1.7]);
axis(axSp, 'off');
title(axSp, 'Speed_input parallel to Distance', 'FontSize', 14, 'FontWeight', 'bold');

% --- Controls ---
btn  = uicontrol(fig, 'Style', 'pushbutton', 'String', 'Recalibrate zero', 'Units', 'pixels', ...
                 'Position', [20 8 130 28], 'UserData', false, ...
                 'Callback', @(src, ~) set(src, 'UserData', true));
btn2 = uicontrol(fig, 'Style', 'pushbutton', 'String', 'Recalibrate directions', 'Units', 'pixels', ...
                 'Position', [160 8 160 28], 'UserData', false, ...
                 'Callback', @(src, ~) set(src, 'UserData', true));

%% ================== STATE ==================
B = nan(20000, 19);        % t, S1..S4 raw (PHYSICAL order), [North East amplitude direction] whisker 1, same for whisker 2, d1..d4, phase, step
n = 0;
cNS = [6 10];  cEW = [7 11];  cMg = [8 12];  cBr = [9 13];
thrP = [thrMin thrMin];  evThrP = [evThrMin evThrMin];   % thresholds per physical sensor
thr = thrP;  evThrW = evThrP;                            % thresholds per logical whisker
thrChanged = false;
calibrating = true;  calibT0 = 0;                        % zero calibration (baseline and noise)

% --- direction calibration ---
wMap = [1 2];                                            % logical whisker -> physical sensor (pair of channels)
Mcal = zeros(2, 2, 2);                                   % per whisker: [North; East] = Mcal * [deviation channel 1; deviation channel 2]
Mcal(:, :, 1) = diag([signNS(1) signEW(1)]);
Mcal(:, :, 2) = diag([signNS(2) signEW(2)]);
runMode = ~doDirCalib;                                   % false until the direction calibration is finished
calSeq = [0 0 0];                                        % steps: [logical whisker, direction (1 = NORTH, 2 = EAST), repetition]
for wL = 1:2                                             % row 1 (wL = 0) = choice of whisker 1
    for dI = 1:2
        for rp = 1:calibReps
            calSeq(end+1, :) = [wL dI rp];               %#ok<AGROW>
        end
    end
end
nSteps = size(calSeq, 1);  calStep = 1;
calU = nan(calibReps, 2, 2, 2);                          % unit directions of the strokes: (repetition, channel, direction, whisker)
calUN = nan(2, 2);  calUE = nan(2, 2);                   % mean NORTH and EAST direction in channel space, per whisker
capActive = false;  capT0 = 0;  capPk = [0 0];  capVec = zeros(2, 2);  capTp = [0 0];
waitRest = true;  restSince = NaN;
calMsg = '';  calMsgUntil = 0;  calMsgOK = true;  calLog = {};

% --- events and speed ---
maxEv = 2000;                                            % events per whisker: peak of each
evTpk = nan(maxEv, 2);  evNS = nan(maxEv, 2);  evEW = nan(maxEv, 2);  evMg = nan(maxEv, 2);
evK = zeros(maxEv, 2);                                   % index of the peak sample in B
evSt = zeros(maxEv, 2);                                  % 0 open | 1 closed, to be paired | 2 paired | 3 single
evN = [0 0];  evMagCur = [0 0];  tLastAbove = [-Inf -Inf];
soloTimeout = pairWin + mergeGap + 1;                    % [s] after which a peak without a partner is "single"

maxRes = 2000;                                           % speed results
resT = nan(maxRes, 1);  resDt = nan(maxRes, 1);  resV = nan(maxRes, 1);  resType = zeros(maxRes, 1);  nRes = 0;
typeNames = {'measured', 'simultaneous', 'single_W1', 'single_W2'};

tLastSample = NaN;  tLastRead = 0;  txtBuf = '';  nPrint = 0;  nBad = 0;  tInfo = 0;

% --- simulator: randomly mounted sensors + operator performing the calibration ---
tSimNext = 0;  evNextT = 0;  simRunInit = false;
pulseT = [-10 -10];  pulseA = [0 0];  pulseBear = [0 0];
simStrokeT = -10;  simStrokeP = 1;  simStrokeV = [0; 0];  simStrokeNext = 0;
simMix = zeros(2, 2, 2);  simP1 = 1;
if strcmp(source, 'simulated')
    for p = 1:2
        if doDirCalib
            ang = 360 * rand;  mir = rand < 0.3;
            simMix(:, :, p) = [cosd(ang) -sind(ang); sind(ang) cosd(ang)] * diag([1, 1 - 2*mir]) * (0.9 + 0.2*rand);
        else
            simMix(:, :, p) = eye(2);
        end
    end
    if doDirCalib && rand < 0.5, simP1 = 2; end
    simW2P = [simP1, 3 - simP1];                         % logical whisker -> physical sensor (ground truth)
    if doDirCalib
        fprintf('[sim] ground truth: whisker 1 = sensor %d | hidden rotation/mirror: sensor 1 %.0f degrees, sensor 2 %.0f degrees\n', ...
                simP1, atan2d(simMix(2,1,1), simMix(1,1,1)), atan2d(simMix(2,1,2), simMix(1,1,2)));
    end
end

%% ================== RECORDING FILES ==================
wallFmt = 'yyyy-MM-dd''T''HH:mm:ss.SSS';
tStartWall = datetime('now', 'Format', wallFmt);         % PC clock at the instant t_s = 0
t0 = tic;
stamp    = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
fileTag  = ['whisker_multi_' stamp];
dataFile = fullfile(logFolder, [fileTag '_data.csv']);
evFile   = fullfile(logFolder, [fileTag '_events.csv']);
resFile  = fullfile(logFolder, [fileTag '_speed.csv']);
calFile  = fullfile(logFolder, [fileTag '_calibration.csv']);
metaFile = fullfile(logFolder, [fileTag '_meta.json']);
hdrData  = ['t_s,S1_raw,S2_raw,S3_raw,S4_raw,W1_North,W1_East,W1_amplitude,W1_direction_deg,' ...
            'W2_North,W2_East,W2_amplitude,W2_direction_deg,d1,d2,d3,d4,phase,step'];
fmtRow   = ['%.4f' repmat(',%.5f', 1, 16) ',%d,%d\n'];
logLines = {};  resLines = {};  nSaved = 0;  tFlush = 0;  nResLogged = 0;  lastInstr = 0;  loopErr = [];
if saveLog
    fid = fopen(dataFile, 'w');
    if fid < 0
        warning('Cannot write to %s: logging is disabled.', logFolder);
        saveLog = false;
    else
        fprintf(fid, '%s\n', hdrData);  fclose(fid);
        fid = fopen(evFile, 'w');   fprintf(fid, 't_s,event,detail\n');  fclose(fid);
        fid = fopen(resFile, 'w');  fprintf(fid, 't_first_peak_s,Dt_s,Speed_cm_s,type\n');  fclose(fid);
        meta = struct();
        meta.script = 'whisker_multi_live_multisave.m';
        meta.recording_start_PC_clock = char(tStartWall);
        meta.t_s_definition = ['t_s = seconds since recording_start (PC clock). Every sample is stamped with ' ...
                                'its arrival time on the PC (serial) or with the simulated time.'];
        meta.source = source;  meta.port = portName;  meta.baud = baudRate;
        meta.serial_columns_S1_S4 = serialCols;
        meta.Distance_North_East_Up_cm = Distance;  meta.Distance_norm_cm = Dn;
        meta.vMax_cm_s = vMax;  meta.pairWin_s = pairWin;  meta.skewS2_s = skewS2;
        meta.direction_calibration = doDirCalib;
        meta.signs_if_no_calibration = struct('signNS', signNS, 'signEW', signEW);
        meta.parameters = struct('calibSec', calibSec, 'baseWin', baseWin, 'baseGuard', baseGuard, 'thrMin', thrMin, ...
                                'kNoise', kNoise, 'evThrMin', evThrMin, 'kEvent', kEvent, 'mergeGap', mergeGap, ...
                                'calibReps', calibReps, 'calibLobeSec', calibLobeSec, 'calibRestSec', calibRestSec, ...
                                'calibMinSin', calibMinSin, 'calibDomRatio', calibDomRatio);
        meta.direction_convention = 'North = +North-South, East = +East-West; direction_deg: 0 = North, 90 = East, 180 = South, 270 = West';
        meta.data_columns = strsplit(hdrData, ',');
        meta.d1_d4 = 'deviation of S1..S4 from the causal baseline (physical channels)';
        meta.phase = '0 = zero calibration | 1 = direction calibration (W1/W2 provisional: recompute from d1..d4 with the final matrix) | 2 = measurement';
        meta.file = struct('data', [fileTag '_data.csv'], 'events', [fileTag '_events.csv'], 'speed', [fileTag '_speed.csv'], ...
                           'calibration', [fileTag '_calibration.csv']);
        try
            metaTxt = jsonencode(meta, 'PrettyPrint', true);
        catch
            metaTxt = jsonencode(meta);
        end
        fid = fopen(metaFile, 'w');  fprintf(fid, '%s', metaTxt);  fclose(fid);
        fprintf('Recording: %s_*.csv  (start %s, PC clock)\n', fullfile(logFolder, fileTag), char(tStartWall));
    end
end
logLines{end+1} = sprintf('0.000,recording_start,"PC clock %s"\n', char(tStartWall));
logLines{end+1} = sprintf('0.000,zero_start,"zero calibration: keep the whiskers still"\n');

%% ================== LOOP REAL-TIME ==================
try
while ishghandle(fig)
    tNow = toc(t0);

    if btn.UserData                                      % zero recalibration
        set(btn, 'UserData', false);
        calibrating = true;  calibT0 = tNow;
        logLines{end+1} = sprintf('%.3f,zero_restart,"zero calibration restarted: keep the whiskers still"\n', tNow);   %#ok<AGROW>
    end
    if btn2.UserData                                     % direction recalibration
        set(btn2, 'UserData', false);
        runMode = false;  calStep = 1;  calU(:) = NaN;  wMap = [1 2];
        Mcal(:, :, 1) = diag([signNS(1) signEW(1)]);  Mcal(:, :, 2) = diag([signNS(2) signEW(2)]);
        thr = thrP;  evThrW = evThrP;  thrChanged = true;
        capActive = false;  waitRest = true;  restSince = NaN;  simRunInit = false;
        evN = [0 0];  evSt(:) = 0;  evMagCur = [0 0];  tLastAbove = [-Inf -Inf];
        calLog = {};  set(hSpHist, 'String', '');  lastInstr = 0;
        logLines{end+1} = sprintf('%.3f,directions_restart,"direction calibration restarts"\n', tNow);   %#ok<AGROW>
    end

    % ---------- ACQUISITION: new samples [S1 S2 S3 S4] with their time ----------
    newVals = zeros(0, 4);
    newT    = zeros(0, 1);
    if strcmp(source, 'serial')
        nb = s.NumBytesAvailable;
        if nb > 0
            txtBuf = [txtBuf, char(read(s, nb, 'uint8'))];                 %#ok<AGROW>
            lastNL = find(txtBuf == newline, 1, 'last');
            if ~isempty(lastNL)
                lines  = regexp(strrep(txtBuf(1:lastNL-1), char(13), ''), '\n', 'split');
                txtBuf = txtBuf(lastNL+1:end);
                for q = 1:numel(lines)
                    ln = regexprep(lines{q}, '[A-Za-z_]+\d*\s*[:=]', '');  % removes labels such as "S1:"
                    vals = str2double(regexp(ln, numPat, 'match'));
                    if any(isletter(regexprep(ln, numPat, '')))            % line with text (header)
                        vals = [];
                    end
                    if nPrint < 8
                        fprintf('line received: "%s"  ->  numbers read: %s\n', strtrim(lines{q}), mat2str(vals));
                        nPrint = nPrint + 1;
                    end
                    if numel(vals) >= max(serialCols) && ~any(isnan(vals(serialCols)))
                        newVals(end+1, :) = vals(serialCols);                      %#ok<AGROW>
                    else
                        nBad = nBad + 1;
                        if nBad <= 3 && ~isempty(strtrim(lines{q}))
                            fprintf('line discarded (at least %d numbers needed): "%s"\n', max(serialCols), strtrim(lines{q}));
                        end
                    end
                end
                nNew = size(newVals, 1);
                if nNew > 0
                    tStamp = linspace(tLastRead, tNow, nNew + 1)';
                    newT   = tStamp(2:end);
                end
            end
            if numel(txtBuf) > 5000, txtBuf = ''; end
        end
        tLastRead = tNow;
    else                                                 % simulated signals (2 sensors)
        while tSimNext <= tNow
            % simulated operator: performs the stroke requested by the current calibration step
            if ~calibrating && ~runMode && calStep <= nSteps && tSimNext >= simStrokeNext && tSimNext > calibT0 + calibSec + 1
                if calStep == 1
                    pS = simP1;  bS = 0;
                else
                    pS = wMap(calSeq(calStep, 1));  bS = 90 * (calSeq(calStep, 2) - 1);   % NORTH = 0, EAST = 90 degrees
                end
                bS = bS + 8 * randn;
                simStrokeT = tSimNext;  simStrokeP = pS;
                simStrokeV = (0.6 + 0.4 * rand) * [cosd(bS); sind(bS)];                     % [North; East]
                simStrokeNext = tSimNext + 2.5;
            end
            % simulated measurement stimuli (after calibration)
            if runMode && ~simRunInit
                evNextT = tSimNext + 3 + 2 * rand;  simRunInit = true;
            end
            if runMode && tSimNext >= evNextT
                bear0 = 360 * rand;
                if rand < simPSimul
                    dtTrue = 0.02 * randn;
                    txtTrue = 'SIMULTANEOUS (extended object)';
                else
                    vTrue = (10 + 50 * rand) * sign(randn);
                    dtTrue = Dn / vTrue;
                    txtTrue = sprintf('v = %+.1f cm/s', vTrue);
                end
                if dtTrue >= 0
                    pulseT = [tSimNext, tSimNext + dtTrue];
                else
                    pulseT = [tSimNext - dtTrue, tSimNext];
                end
                pulseA    = (0.5 + 0.7 * rand) * (0.8 + 0.4 * rand(1, 2));
                pulseBear = bear0 + [0, 8 * randn];
                evNextT   = tSimNext + abs(dtTrue) + 3 + 2 * rand;
                fprintf('[sim] true stimulus at t = %5.1f s: %s | Dt = %+.3f s | direction %s (%03.0f degrees)\n', ...
                        tSimNext, txtTrue, dtTrue, dirLabel(bear0), mod(bear0, 360));
            end
            drift = 0.02 * sin(2*pi*0.05*tSimNext);
            r = [0.10 0.05 0.12 0.07] + drift * [1 -1 -1 1];
            gS = exp(-((tSimNext - simStrokeT - 0.15) / 0.10) ^ 2);
            r(2*simStrokeP-1:2*simStrokeP) = r(2*simStrokeP-1:2*simStrokeP) + gS * (simMix(:, :, simStrokeP) * simStrokeV)';
            g = pulseA .* exp(-((tSimNext - pulseT - 0.15) / 0.08) .^ 2);
            for w = 1:2
                pP = simW2P(w);
                wv = g(w) * [cosd(pulseBear(w)); sind(pulseBear(w))];                       % [North; East]
                r(2*pP-1:2*pP) = r(2*pP-1:2*pP) + (simMix(:, :, pP) * wv)';
            end
            newVals(end+1, :) = r + 0.011 * randn(1, 4);                           %#ok<AGROW>
            newT(end+1, 1)    = tSimNext;                                          %#ok<AGROW>
            tSimNext = tSimNext + 1 / simRate;
        end
    end

    % ---------- PROCESSING sample by sample (causal) ----------
    yNeed = yLim;
    for q = 1:size(newVals, 1)
        n = n + 1;
        if n > size(B, 1), B = [B; nan(20000, 19)]; end                        %#ok<AGROW>
        tq = newT(q);  rawq = newVals(q, :);

        lo  = max(1, n - 2000);
        seg = B(lo:n-1, 1:5);
        if isempty(seg)
            bq = rawq;
        else
            if calibrating
                m = seg(:, 1) >= calibT0;
            else
                m = seg(:, 1) >= tq - baseWin - baseGuard & seg(:, 1) <= tq - baseGuard;
            end
            if nnz(m) < 3, m = true(size(seg, 1), 1); end
            bq = median(seg(m, 2:5), 1);                                       % baseline of the 4 physical channels
        end
        dRaw  = rawq - bq;                                                     % deviations from the baseline (physical channels)
        dmagP = [hypot(dRaw(1), dRaw(2)), hypot(dRaw(3), dRaw(4))];            % response of each physical sensor

        row = nan(1, 19);  row(1) = tq;  row(2:5) = rawq;  row(14:17) = dRaw;
        if calibrating, row(18) = 0;  row(19) = 0;                             % phase 0: zero calibration
        elseif ~runMode, row(18) = 1;  row(19) = calStep;                      % phase 1: direction calibration
        else, row(18) = 2;  row(19) = 0;                                       % phase 2: measurement
        end
        nsw = zeros(1, 2);  ewv = zeros(1, 2);  mgw = zeros(1, 2);
        for w = 1:2
            p  = wMap(w);                                                      % physical sensor of logical whisker w
            vq = Mcal(:, :, w) * dRaw(2*p-1:2*p)';                             % [North; East]
            nsw(w) = vq(1);  ewv(w) = vq(2);
            mgw(w) = hypot(nsw(w), ewv(w));
            row(cNS(w)) = nsw(w);  row(cEW(w)) = ewv(w);  row(cMg(w)) = mgw(w);
            row(cBr(w)) = mod(90 - atan2d(nsw(w), ewv(w)), 360);
        end
        B(n, :) = row;
        tLastSample = tq;
        yNeed = max([yNeed, 1.1 * abs(nsw), 1.1 * abs(ewv)]);

        % ----- direction calibration: stroke capture and steps -----
        if ~calibrating && ~runMode && calStep <= nSteps
            if waitRest                                                        % wait for the whisker to return to rest
                if all(dmagP < thrP)
                    if isnan(restSince), restSince = tq; end
                    if tq - restSince >= calibRestSec, waitRest = false;  restSince = NaN; end
                else
                    restSince = NaN;
                end
            elseif ~capActive && any(dmagP >= evThrP)                          % start of a stroke
                capActive = true;  capT0 = tq;  capPk = [0 0];  capVec = zeros(2, 2);
            end
            if capActive
                for p = 1:2
                    if dmagP(p) > capPk(p)
                        capPk(p) = dmagP(p);  capVec(p, :) = dRaw(2*p-1:2*p);  capTp(p) = tq;
                    end
                end
                if tq - capT0 >= calibLobeSec                                  % window closed: evaluate the stroke
                    capActive = false;  waitRest = true;  restSince = NaN;
                    [pkMax, pS] = max(capPk);
                    pOth = 3 - pS;
                    domOK = pkMax >= calibDomRatio * max(capPk(pOth), eps);
                    if calStep == 1                                            % --- choice of whisker 1 ---
                        if domOK
                            wMap = [pS, pOth];
                            thr = thrP(wMap);  evThrW = evThrP(wMap);  thrChanged = true;
                            calMsg = sprintf('OK: WHISKER 1 = sensor with channels S%d/S%d', 2*pS-1, 2*pS);
                            calMsgOK = true;  calStep = calStep + 1;
                            logLines{end+1} = sprintf('%.4f,whisker1_choice,"whisker 1 = physical sensor %d (channels S%d/S%d); amplitude %.3f"\n', ...
                                                      capTp(pS), pS, 2*pS-1, 2*pS, pkMax);   %#ok<AGROW>
                        else
                            calMsg = 'Both whiskers responded: stimulate ONLY ONE';
                            calMsgOK = false;
                            logLines{end+1} = sprintf('%.4f,stroke_rejected,"whisker 1 choice: both responded (%.3f and %.3f)"\n', ...
                                                      capTp(pS), capPk(1), capPk(2));   %#ok<AGROW>
                        end
                    else                                                       % --- direction stroke ---
                        wL = calSeq(calStep, 1);  dI = calSeq(calStep, 2);  rp = calSeq(calStep, 3);
                        pW = wMap(wL);
                        if pS == pW && domOK
                            calU(rp, :, dI, wL) = capVec(pW, :) / capPk(pW);
                            calMsg = sprintf('OK: whisker %d, %s %d/%d recorded (amplitude %.2f)', wL, dirNames{dI}, rp, calibReps, capPk(pW));
                            calMsgOK = true;  calStep = calStep + 1;
                            logLines{end+1} = sprintf('%.4f,stroke_ok,"whisker %d; %s %d/%d; amplitude %.3f"\n', ...
                                                      capTp(pS), wL, dirNames{dI}, rp, calibReps, capPk(pW));   %#ok<AGROW>
                            if calStep > nSteps || calSeq(calStep, 1) ~= wL   % whisker wL completed: matrix
                                uN = mean(calU(:, :, 1, wL), 1);  uN = uN / norm(uN);
                                uE = mean(calU(:, :, 2, wL), 1);  uE = uE / norm(uE);
                                sinA = abs(uN(1) * uE(2) - uN(2) * uE(1));
                                if sinA < calibMinSin
                                    calMsg = sprintf('Whisker %d: NORTH and EAST too similar (%.0f degrees): REPEAT whisker %d', ...
                                                     wL, asind(min(1, sinA)), wL);
                                    calMsgOK = false;
                                    calU(:, :, :, wL) = NaN;
                                    calStep = find(calSeq(:, 1) == wL & calSeq(:, 2) == 1 & calSeq(:, 3) == 1, 1);
                                    logLines{end+1} = sprintf('%.4f,whisker_repeat,"whisker %d: NORTH and EAST too similar (%.0f deg)"\n', ...
                                                              capTp(pS), wL, asind(min(1, sinA)));   %#ok<AGROW>
                                else
                                    Mcal(:, :, wL) = inv([uN', uE']);          % [North; East] = M * deviations
                                    calUN(wL, :) = uN;  calUE(wL, :) = uE;
                                    calLog{end+1} = sprintf('whisker %d (sensor %d): NORTH %+4.0f degrees, EAST %+4.0f degrees in the channels', ...
                                                            wL, pW, atan2d(uN(2), uN(1)), atan2d(uE(2), uE(1)));      %#ok<AGROW>
                                    fprintf('%s | NORTH-EAST angle = %.0f degrees\n', calLog{end}, asind(min(1, sinA)));
                                    logLines{end+1} = sprintf('%.4f,whisker_matrix,"whisker %d; physical sensor %d; M=[%.5f %.5f; %.5f %.5f]; NORTH-EAST angle %.0f deg"\n', ...
                                                              capTp(pS), wL, pW, Mcal(1, 1, wL), Mcal(1, 2, wL), Mcal(2, 1, wL), Mcal(2, 2, wL), ...
                                                              asind(min(1, sinA)));   %#ok<AGROW>
                                end
                            end
                            if calStep > nSteps                                % calibration finished: start
                                runMode = true;
                                evN = [0 0];  evSt(:) = 0;  evMagCur = [0 0];  tLastAbove = [-Inf -Inf];
                                calMsg = 'CALIBRATION COMPLETE - starting!';  calMsgOK = true;
                                fprintf('Direction calibration complete: whisker 1 = sensor %d, whisker 2 = sensor %d\n', wMap(1), wMap(2));
                                set(hSpHist, 'String', '');
                                logLines{end+1} = sprintf('%.4f,calibration_done,"whisker 1 = physical sensor %d | whisker 2 = physical sensor %d"\n', ...
                                                          tq, wMap(1), wMap(2));   %#ok<AGROW>
                                logLines{end+1} = sprintf('%.4f,measurement_start,"measurement starts"\n', tq);   %#ok<AGROW>
                                if saveLog
                                    C = table((1:2)', wMap(:), squeeze(Mcal(1, 1, :)), squeeze(Mcal(1, 2, :)), squeeze(Mcal(2, 1, :)), squeeze(Mcal(2, 2, :)), ...
                                              calUN(:, 1), calUN(:, 2), calUE(:, 1), calUE(:, 2), thrP(wMap)', evThrP(wMap)', repmat(tq, 2, 1), ...
                                              'VariableNames', {'whisker', 'physical_sensor', 'M11', 'M12', 'M21', 'M22', ...
                                                                'NORTH_ch1', 'NORTH_ch2', 'EAST_ch1', 'EAST_ch2', ...
                                                                'dead_zone', 'stimulus_threshold', 't_completed_s'});
                                    writetable(C, calFile);
                                end
                            end
                        else
                            calMsg = sprintf('Stroke rejected: stimulate WHISKER %d (only that one)', wL);
                            calMsgOK = false;
                            logLines{end+1} = sprintf('%.4f,stroke_rejected,"expected: whisker %d %s %d/%d; physical sensor %d responded (amplitude %.3f vs %.3f)"\n', ...
                                                      capTp(pS), wL, dirNames{dI}, rp, calibReps, pS, pkMax, capPk(pOth));   %#ok<AGROW>
                        end
                    end
                    calMsgUntil = tNow + 1.5;
                    if calMsgOK && calibBeep, beep; end
                    if ~isempty(calLog), set(hSpHist, 'String', calLog(end:-1:max(1, numel(calLog)-4))); end
                end
            end
        end

        if ~calibrating && runMode                                             % stimulus detection per whisker
            for w = 1:2
                if mgw(w) >= evThrW(w) && evN(w) < maxEv
                    if (tq - tLastAbove(w)) > mergeGap                         % new stimulus
                        if evN(w) > 0 && evSt(evN(w), w) == 0, evSt(evN(w), w) = 1; end
                        evN(w) = evN(w) + 1;  evSt(evN(w), w) = 0;  evMagCur(w) = 0;
                    end
                    tLastAbove(w) = tq;
                    if mgw(w) > evMagCur(w)
                        evMagCur(w) = mgw(w);
                        evTpk(evN(w), w) = tq;   evNS(evN(w), w) = nsw(w);  evEW(evN(w), w) = ewv(w);
                        evMg(evN(w), w)  = mgw(w);  evK(evN(w), w) = n;
                    end
                end
            end
        end
    end
    if yNeed > yLim
        yLim = yNeed;
        ylim(axS(1), [-yLim yLim]);  ylim(axS(2), [-yLim yLim]);  ylim(axMg, [0 yLim]);
    end

    % ---------- end of zero calibration: noise, thresholds, sampling rate ----------
    if calibrating && tNow >= calibT0 + calibSec
        calibrating = false;
        if n > 0
            mC = B(1:n, 1) >= calibT0;
            X  = B(mC, 2:5);
            if size(X, 1) >= 5
                nz  = 1.4826 * median(abs(X - median(X, 1)), 1);               % noise (MAD) of the 4 channels
                nzP = [max(nz(1:2)), max(nz(3:4))];
                thrP   = max(thrMin, kNoise * nzP);                            % per physical sensor
                evThrP = max(evThrMin, kEvent * nzP);
                thr = thrP(wMap);  evThrW = evThrP(wMap);  thrChanged = true;
                tC = B(mC, 1);
                fsEst = (numel(tC) - 1) / (tC(end) - tC(1));
                fprintf('Zero calibration finished. Noise: S1 %.4f | S2 %.4f | S3 %.4f | S4 %.4f\n', nz);
                fprintf('  dead zone sensor A %.3f, B %.3f | stimulus threshold A %.3f, B %.3f\n', thrP, evThrP);
                fprintf('  sampling rate ~%.1f Hz -> resolution on Dt ~%.0f ms\n', fsEst, 1000 / fsEst);
                fprintf('  with |D| = %.1f cm the maximum measurable speed is ~%.0f cm/s', Dn, Dn * fsEst);
                if vMax > Dn * fsEst
                    fprintf('  (< vMax = %.0f: above that value you may not be able to tell it from simultaneous)', vMax);
                end
                fprintf('\n');
                logLines{end+1} = sprintf('%.3f,zero_end,"noise S1..S4 = %.5f %.5f %.5f %.5f; dead zone A %.3f B %.3f; stimulus threshold A %.3f B %.3f; fs %.2f Hz"\n', ...
                                          tNow, nz, thrP, evThrP, fsEst);   %#ok<AGROW>
                if runMode
                    logLines{end+1} = sprintf('%.3f,measurement_start,"measurement starts"\n', tNow);   %#ok<AGROW>
                else
                    fprintf('\n--- DIRECTION CALIBRATION: follow the instructions written at the top of the window ---\n');
                end
            end
        end
    end
    if thrChanged                                        % update the threshold lines in the plots
        thrChanged = false;
        for w = 1:2
            set(hThS(w, :), {'YData'}, {[thr(w) thr(w)]; [-thr(w) -thr(w)]});
            set(hThMg(w), 'YData', [evThrW(w) evThrW(w)]);
            set(hThC(w), 'XData', thr(w)*cos(th), 'YData', thr(w)*sin(th));
        end
    end

    % ---------- closing of the stimuli and refinement of the peak time ----------
    for w = 1:2
        if evN(w) > 0 && evSt(evN(w), w) == 0 && (tNow - tLastAbove(w)) > mergeGap
            k = evK(evN(w), w);
            if k > 1 && k < n
                y1 = B(k-1, cMg(w));  y2 = B(k, cMg(w));  y3 = B(k+1, cMg(w));
                den = y1 - 2*y2 + y3;
                if den < 0                                                     % parabola through the 3 samples around the peak
                    dl = max(-0.5, min(0.5, 0.5 * (y1 - y3) / den));
                    if dl >= 0
                        evTpk(evN(w), w) = B(k, 1) + dl * (B(k+1, 1) - B(k, 1));
                    else
                        evTpk(evN(w), w) = B(k, 1) + dl * (B(k, 1) - B(k-1, 1));
                    end
                end
            end
            evSt(evN(w), w) = 1;
            bE = mod(90 - atan2d(evNS(evN(w), w), evEW(evN(w), w)), 360);
            logLines{end+1} = sprintf('%.4f,stimulus_W%d,"%s (%.0f deg); North %.4f; East %.4f; amplitude %.4f"\n', ...
                                      evTpk(evN(w), w), w, dirLabel(bE), bE, evNS(evN(w), w), evEW(evN(w), w), evMg(evN(w), w));   %#ok<AGROW>
        end
    end

    % ---------- pairing of the peaks of the two whiskers and speed ----------
    newRes = false;
    i1 = find(evSt(1:evN(1), 1) == 1, 1, 'last');        % last closed unpaired stimulus, whisker 1
    i2 = find(evSt(1:evN(2), 2) == 1, 1, 'last');        % same for whisker 2
    if ~isempty(i1) && ~isempty(i2)
        dtp = (evTpk(i2, 2) - skewS2) - evTpk(i1, 1);    % Dt = t2 - t1
        if abs(dtp) <= pairWin
            nRes = nRes + 1;  newRes = true;
            resT(nRes) = min(evTpk(i1, 1), evTpk(i2, 2) - skewS2);
            resDt(nRes) = dtp;
            if abs(dtp) < Dn / vMax
                resType(nRes) = 2;                       % simultaneous: speed > vMax
            else
                resType(nRes) = 1;
                resV(nRes) = Dn / dtp;                   % cm/s with sign
            end
            evSt(i1, 1) = 2;  evSt(i2, 2) = 2;
        elseif dtp > 0                                   % too far apart: the older one stays single
            nRes = nRes + 1;  newRes = true;
            resT(nRes) = evTpk(i1, 1);  resType(nRes) = 3;  evSt(i1, 1) = 3;
        else
            nRes = nRes + 1;  newRes = true;
            resT(nRes) = evTpk(i2, 2);  resType(nRes) = 4;  evSt(i2, 2) = 3;
        end
    end
    for w = 1:2                                          % peaks without a partner within the timeout
        for e = find(evSt(1:evN(w), w) == 1)'
            if tNow - evTpk(e, w) > soloTimeout && nRes < maxRes
                nRes = nRes + 1;  newRes = true;
                resT(nRes) = evTpk(e, w);  resType(nRes) = 2 + w;  evSt(e, w) = 3;
            end
        end
    end

    for kj = nResLogged+1:nRes                           % every new result goes to the files
        resLines{end+1} = sprintf('%.4f,%.4f,%.3f,%s\n', resT(kj), resDt(kj), resV(kj), typeNames{resType(kj)});   %#ok<AGROW>
        logLines{end+1} = sprintf('%.4f,impact,"%s; Dt_s=%.4f; Speed_cm_s=%.2f"\n', ...
                                  resT(kj), typeNames{resType(kj)}, resDt(kj), resV(kj));   %#ok<AGROW>
    end
    nResLogged = nRes;

    if newRes                                            % update the speed panel
        kr = nRes;
        set(hSpArr, 'Visible', 'off');  set(hSpBand, 'Visible', 'off');
        switch resType(kr)
            case 1
                vv = resV(kr);
                if vv > 0
                    set(hSpArr, 'XData', -0.9, 'UData',  1.8, 'Visible', 'on');
                    txtMove = sprintf('motion from whisker 1 towards whisker 2 (%s)', dirPosTxt);
                else
                    set(hSpArr, 'XData',  0.9, 'UData', -1.8, 'Visible', 'on');
                    txtMove = sprintf('motion from whisker 2 towards whisker 1 (%s)', dirNegTxt);
                end
                set(hSpV, 'String', sprintf('Speed_input // Distance = %+.1f cm/s', vv), 'Color', [0.05 0.50 0.15]);
                set(hSpSub, 'String', sprintf('Dt = t2 - t1 = %+.0f ms   |   %.2f m/s   |   %s', ...
                                              1000 * resDt(kr), abs(vv) / 100, txtMove));
            case 2
                set(hSpBand, 'Visible', 'on');
                set(hSpV, 'String', sprintf('SIMULTANEOUS IMPACT  (v > %.0f cm/s)', vMax), 'Color', [0.90 0.45 0.00]);
                set(hSpSub, 'String', sprintf('Dt = %+.0f ms < %.0f ms:  extended object hitting both whiskers together', ...
                                              1000 * resDt(kr), 1000 * Dn / vMax));
            case 3
                set(hSpV, 'String', 'Impact on a single whisker (1)', 'Color', [0.45 0.45 0.45]);
                set(hSpSub, 'String', 'no matching peak on whisker 2');
            case 4
                set(hSpV, 'String', 'Impact on a single whisker (2)', 'Color', [0.45 0.45 0.45]);
                set(hSpSub, 'String', 'no matching peak on whisker 1');
        end
        kk = max(1, nRes - 4):nRes;
        histLines = cell(1, numel(kk));
        for j = 1:numel(kk)
            kj = kk(j);
            switch resType(kj)
                case 1, histLines{j} = sprintf('t=%7.1f s  Dt=%+7.0f ms  v=%+8.1f cm/s', resT(kj), 1000 * resDt(kj), resV(kj));
                case 2, histLines{j} = sprintf('t=%7.1f s  Dt=%+7.0f ms  SIMULTANEOUS', resT(kj), 1000 * resDt(kj));
                case 3, histLines{j} = sprintf('t=%7.1f s  single whisker 1', resT(kj));
                case 4, histLines{j} = sprintf('t=%7.1f s  single whisker 2', resT(kj));
            end
        end
        set(hSpHist, 'String', histLines(end:-1:1));
        switch resType(kr)
            case 1, fprintf('t = %6.1f s: Dt = %+.0f ms -> Speed_input = %+.1f cm/s\n', resT(kr), 1000 * resDt(kr), resV(kr));
            case 2, fprintf('t = %6.1f s: Dt = %+.0f ms -> SIMULTANEOUS (v > %.0f cm/s)\n', resT(kr), 1000 * resDt(kr), vMax);
            otherwise, fprintf('t = %6.1f s: impact on a single whisker (%d)\n', resT(kr), resType(kr) - 2);
        end
    end

    % ---------- GRAPHICS ----------
    if n > 0
        lo = max(1, n - 6000);
        i0 = lo - 1 + find(B(lo:n, 1) >= tNow - winShow, 1, 'first');
        iT = lo - 1 + find(B(lo:n, 1) >= tNow - trailSec, 1, 'first');
        for w = 1:2
            if ~isempty(i0)
                set(hNSl(w), 'XData', B(i0:n, 1), 'YData', B(i0:n, cNS(w)));
                set(hEWl(w), 'XData', B(i0:n, 1), 'YData', B(i0:n, cEW(w)));
                set(hMg(w),  'XData', B(i0:n, 1), 'YData', B(i0:n, cMg(w)));
            end
            set(hNSp(w), 'XData', B(n, 1), 'YData', B(n, cNS(w)));
            set(hEWp(w), 'XData', B(n, 1), 'YData', B(n, cEW(w)));
            set(hMgEv(w), 'XData', evTpk(1:evN(w), w), 'YData', evMg(1:evN(w), w));
            if ~isempty(iT)
                set(hTrail(w), 'XData', B(iT:n, cEW(w)), 'YData', B(iT:n, cNS(w)));
            end
        end
    end
    xlim(axS(1), [tNow - winShow, tNow + 0.02 * winShow]);

    % calibration instruction shown in the banner (used to synchronize the video)
    if ~calibrating && ~runMode && tNow >= calMsgUntil && calStep ~= lastInstr && calStep <= nSteps
        lastInstr = calStep;
        if calStep == 1
            instrTxt = 'choose whisker 1: stimulate the whisker you want to call WHISKER 1';
        else
            instrTxt = sprintf('whisker %d: stimulate %s (%d/%d)', calSeq(calStep, 1), dirNames{calSeq(calStep, 2)}, ...
                               calSeq(calStep, 3), calibReps);
        end
        logLines{end+1} = sprintf('%.3f,instruction,"%s"\n', tNow, instrTxt);   %#ok<AGROW>
    end

    % banner with the instructions
    if calibrating
        banTxt = {sprintf('ZERO CALIBRATION  -  keep both whiskers STILL  (%.0f s)', max(0, calibT0 + calibSec - tNow)), ...
                  'measuring baseline and noise'};
        banCol = [1.00 0.93 0.60];
    elseif ~runMode
        if tNow < calMsgUntil
            banTxt = {calMsg};
            if calMsgOK, banCol = [0.75 0.95 0.75]; else, banCol = [1.00 0.75 0.70]; end
        elseif calStep == 1
            banTxt = {'DIRECTION CALIBRATION  -  CHOOSE WHISKER 1', ...
                      'stimulate the whisker you want to call WHISKER 1 (the base)'};
            banCol = [1.00 0.93 0.60];
        else
            wL = calSeq(calStep, 1);  dI = calSeq(calStep, 2);  rp = calSeq(calStep, 3);  pW = wMap(wL);
            banTxt = {sprintf('DIRECTION CALIBRATION  -  WHISKER %d:  stimulate %s   (%d/%d)', wL, dirNames{dI}, rp, calibReps), ...
                      sprintf('whisker %d = sensor S%d/S%d   |   push towards %s and release', wL, 2*pW-1, 2*pW, dirNames{dI})};
            banCol = [1.00 0.93 0.60];
        end
    else
        if tNow < calMsgUntil
            banTxt = {calMsg};  banCol = [0.75 0.95 0.75];
        else
            banTxt = {'MEASUREMENT IN PROGRESS'};  banCol = [0.88 0.95 0.88];
        end
    end
    set(hBan, 'String', banTxt, 'BackgroundColor', banCol);

    noData = isnan(tLastSample) || (tNow - tLastSample > 1.5);
    for w = 1:2
        if calibrating
            set(hArrow(w), 'Visible', 'off');  set(hTip(w), 'XData', NaN, 'YData', NaN);
            lineNow = 'zero calibration...';
            colNow  = [0.85 0.55 0.00];
        elseif noData
            set(hArrow(w), 'Visible', 'off');  set(hTip(w), 'XData', NaN, 'YData', NaN);
            lineNow = 'NO DATA from the sensor';
            colNow  = [0.6 0.0 0.6];
        else
            nsN = B(n, cNS(w));  ewN = B(n, cEW(w));  mgN = B(n, cMg(w));
            if mgN >= thr(w)
                sc = min(1, Rmax / mgN);
                set(hArrow(w), 'UData', ewN * sc, 'VData', nsN * sc, 'Visible', 'on');
                set(hTip(w), 'XData', ewN * sc, 'YData', nsN * sc);
                lineNow = sprintf('%s  (%03.0f degrees, amplitude %.2f)', dirLabel(B(n, cBr(w))), B(n, cBr(w)), mgN);
                colNow  = [0.85 0.10 0.10];
            else
                set(hArrow(w), 'Visible', 'off');  set(hTip(w), 'XData', NaN, 'YData', NaN);
                lineNow = 'at rest';
                colNow  = [0.5 0.5 0.5];
            end
        end
        if runMode && evN(w) > 0 && ~isnan(evTpk(evN(w), w))
            nsE = evNS(evN(w), w);  ewE = evEW(evN(w), w);
            bearE = mod(90 - atan2d(nsE, ewE), 360);
            scE = min(1, Rmax / hypot(nsE, ewE));
            set(hGhost(w), 'UData', ewE * scE, 'VData', nsE * scE, 'Visible', 'on');
            lineLast = sprintf('last stimulus: %s (%.0f s ago) | total: %d', dirLabel(bearE), tNow - evTpk(evN(w), w), evN(w));
        else
            set(hGhost(w), 'Visible', 'off');
            lineLast = 'no stimulus yet';
        end
        set(hTitC(w), 'String', {sprintf('WHISKER %d', w), lineNow, lineLast}, 'Color', colNow);
    end

    if tNow - tInfo > 0.5                                % acquisition info (twice per second)
        tInfo = tNow;
        if n > 1
            rate = nnz(B(max(1, n - 500):n, 1) >= tNow - 5) / min(5, tNow);
            xlabel(axMg, sprintf('Time [s]    |    samples: %d    ~%.1f Hz', n, rate));
        end
    end

    % ---------- chunked writing to disk (nothing is lost if the program stops) ----------
    if tNow - tFlush >= logFlushSec
        tFlush = tNow;
        if saveLog
            if n > nSaved
                fid = fopen(dataFile, 'a');
                if fid > 0, fprintf(fid, fmtRow, B(nSaved+1:n, :)');  fclose(fid);  nSaved = n; end
            end
            if ~isempty(logLines)
                fid = fopen(evFile, 'a');
                if fid > 0, fprintf(fid, '%s', logLines{:});  fclose(fid);  logLines = {}; end
            end
            if ~isempty(resLines)
                fid = fopen(resFile, 'a');
                if fid > 0, fprintf(fid, '%s', resLines{:});  fclose(fid);  resLines = {}; end
            end
        else
            logLines = {};  resLines = {};
        end
    end

    drawnow limitrate;
    if ~ishghandle(fig), break; end
    pause(0.005);
end
catch ME
    if ishghandle(fig), loopErr = ME; end                % real error (not just the window being closed): save first, then rethrow
end

%% ================== CLOSING AND SAVING ==================
if strcmp(source, 'serial'), clear s; end                % closes the serial port
if saveLog
    tEndWall = datetime('now', 'Format', wallFmt);
    logLines{end+1} = sprintf('%.3f,recording_end,"PC clock %s; samples %d"\n', toc(t0), char(tEndWall), n);
    if n > nSaved
        fid = fopen(dataFile, 'a');
        if fid > 0, fprintf(fid, fmtRow, B(nSaved+1:n, :)');  fclose(fid);  nSaved = n; end
    end
    fid = fopen(evFile, 'a');
    if fid > 0, fprintf(fid, '%s', logLines{:});  fclose(fid);  logLines = {}; end
    if ~isempty(resLines)
        fid = fopen(resFile, 'a');
        if fid > 0, fprintf(fid, '%s', resLines{:});  fclose(fid);  resLines = {}; end
    end
    fprintf('\nSaved (%d samples, %d impacts) in %s:\n', n, nRes, logFolder);
    fprintf('  %s_data.csv | _events.csv | _speed.csv | _calibration.csv | _meta.json\n', fileTag);
end
if ~isempty(loopErr), rethrow(loopErr); end

%% ================== LOCAL FUNCTION ==================
function s = dirLabel(bearing)
% bearing in degrees: 0 = North, 90 = East, 180 = South, 270 = West
names = {'NORTH', 'NORTH-EAST', 'EAST', 'SOUTH-EAST', 'SOUTH', 'SOUTH-WEST', 'WEST', 'NORTH-WEST'};
s = names{mod(round(bearing / 45), 8) + 1};
end

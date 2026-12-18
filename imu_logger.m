%% imu_logger.m  -  live roll/pitch/yaw from the Arduino IMU_Fusion sketch + data.csv + Simulink variables
%
% Needs : IMU_Fusion.ino (this version) flashed with LOG_TO_LAPTOP = true. Baud 115200, as in the sketch.
% Files : imu_logger.m, imu_convert.m, imu_prepare_simulink.m, quat2ardRPY.m  (same folder).
% Uses  : base MATLAB only (serialport). The MATLAB Support Package for Arduino's arduino() object is
%         NOT used for streaming: it flashes its own server firmware, which would replace IMU_Fusion.
%
% What happens:
%   1. Opening the port resets the Arduino, so its calibration starts again. Follow the big prompts
%      in the figure: still for gyro -> 6 sides -> rotate for mag -> flat and still.
%   2. The '#CAL' line (all calibration constants) and '#INIT' line are captured -> data_cal.mat.
%   3. Streaming: live plots of Trig / CF / EKF angles, every received sample appended to data.csv.
%      KEEP THE SENSOR STILL FOR THE FIRST ~2 s of streaming (used for the noise estimate).
%   4. Press STOP (or close the figure). imu_prepare_simulink then builds the From Workspace variables.
%      Ctrl+C is also safe: data.csv and the port are closed; then run  imu_prepare_simulink  yourself.

function imu_logger()
clc;

%% ---------------- user settings ----------------
PORT        = "COM12";        % serialportlist("available") lists ports. Linux: "/dev/ttyACM0", Mac: "/dev/tty.usbmodem..."
BAUD        = 115200;        % same as Serial.begin(115200) in the sketch
OUT_CSV     = "data.csv";
CAL_MAT     = "data_cal.mat";
WINDOW_S    = 10;            % seconds shown in the live plot
MAX_RUN_S   = inf;           % stop automatically after this many seconds of streaming
SETUP_TIMEOUT_S = 600;       % give up if calibration never finishes

%% ---------------- figure ----------------
fig = figure('Name', 'IMU fusion - Arduino', 'NumberTitle', 'off', 'Color', 'w', ...
             'Position', [100 80 1000 750]);
statusTxt = uicontrol(fig, 'Style', 'text', 'Units', 'normalized', 'Position', [0.02 0.93 0.80 0.06], ...
             'FontSize', 13, 'FontWeight', 'bold', 'BackgroundColor', 'w', 'HorizontalAlignment', 'left', ...
             'String', 'Opening port...');
stopBtn = uicontrol(fig, 'Style', 'togglebutton', 'String', 'STOP', 'Units', 'normalized', ...
             'Position', [0.85 0.935 0.12 0.05], 'FontSize', 12, 'FontWeight', 'bold');

names  = ["Roll", "Pitch", "Yaw"];
cols   = [0.55 0.55 0.55; 0.00 0.45 0.74; 0.85 0.33 0.10];   % Trig grey, CF blue, EKF orange
srcs   = ["Trig", "CF", "EKF"];
ax = gobjects(1,3); hl = gobjects(3,3);
for i = 1:3
    ax(i) = axes(fig, 'Position', [0.08, 0.64 - 0.285*(i-1), 0.89, 0.24]);
    hold(ax(i), 'on'); grid(ax(i), 'on'); box(ax(i), 'on');
    for j = 1:3
        hl(i,j) = animatedline(ax(i), 'Color', cols(j,:), 'LineWidth', 1.2 + 0.4*(j > 1));
    end
    ylabel(ax(i), names(i) + " (deg)");
    legend(ax(i), srcs, 'Location', 'northwest', 'Orientation', 'horizontal');
end
xlabel(ax(3), 'time (s)');
ylim(ax(1), [-180 180]); ylim(ax(2), [-90 90]); ylim(ax(3), [-180 180]);
drawnow;

%% ---------------- open serial (resets the board) ----------------
try, delete(serialportfind); catch, end            % close ports left open by an earlier run (R2024a+)
s = serialport(PORT, BAUD, "Timeout", 2);
configureTerminator(s, "CR/LF");
cleanupPort = onCleanup(@() delete(s));            % closes the port when the script ends or errors
warning('off', 'serialport:serialport:ReadlineWarning');
flush(s);

%% ---------------- phase 1: calibration (runs on the Arduino) ----------------
CAL = []; INIT = [];
t0 = tic;
fprintf('--- Arduino setup / calibration (if nothing appears in ~5 s, press the Arduino RESET button) ---\n');
while true
    if ~isvalid(fig), error('Figure closed during calibration.'); end
    if toc(t0) > SETUP_TIMEOUT_S, error('Calibration did not finish within %d s.', SETUP_TIMEOUT_S); end
    ln = readline(s);
    if isempty(ln) || ismissing(ln), drawnow; continue; end
    ln = strtrim(ln);
    if ln == "", continue; end

    if startsWith(ln, "#CAL")
        CAL = parseCal(ln);
        fprintf('[calibration constants received]\n');
    elseif startsWith(ln, "#INIT")
        v = sscanf(extractAfter(ln, "#INIT,"), '%f,');
        INIT.a0_g = v(1:3).'; INIT.m0_uT = v(4:6).';
    elseif startsWith(ln, "#COLS")
        % column list, informational
    elseif startsWith(ln, "RollRaw:")
        error('The sketch is in Serial Plotter mode. Set LOG_TO_LAPTOP = true and re-upload.');
    elseif startsWith(ln, "$")
        if isempty(CAL)
            error(['Data is streaming but no #CAL line was seen. Press the Arduino RESET button ' ...
                   'right after starting this script, or re-run.']);
        end
    else
        fprintf('%s\n', ln);
        if ~all(char(ln) == '.')                    % keep the mag-calibration dots out of the big label
            set(statusTxt, 'String', char(ln));
        end
        if contains(ln, "FAILED") || startsWith(ln, "No magnetometer") || startsWith(ln, "Too few valid")
            error('Arduino stopped: %s', ln);
        end
        if startsWith(ln, "Running")
            break
        end
    end
    drawnow limitrate;
end
if isempty(CAL), error('No #CAL line received. Is THIS IMU_Fusion.ino (LOG_TO_LAPTOP = true) flashed?'); end
if isempty(INIT), INIT.a0_g = [0 0 1]; INIT.m0_uT = [NaN NaN NaN]; end
save(CAL_MAT, 'CAL', 'INIT');
Fs = CAL.logHz; if Fs <= 0, Fs = 20; end
fprintf('Streaming (nominal %g Hz). Keep the sensor still for ~2 s, then move it. Press STOP to finish.\n', Fs);
set(statusTxt, 'String', 'Streaming  -  keep still ~2 s, then move. Press STOP to finish.');

%% ---------------- phase 2: streaming ----------------
NCOL_IN = 24;   % numbers after '$': t_us, 9 raw, magFlag, 9 angles, 4 quat
hdr = ["t_s","t_us", ...
       "ax_raw","ay_raw","az_raw","gx_raw","gy_raw","gz_raw","mx_raw","my_raw","mz_raw", ...
       "mag_new","mag_ovf","mag_held", ...
       "roll_trig","pitch_trig","yaw_trig","roll_cf","pitch_cf","yaw_cf","roll_ekf","pitch_ekf","yaw_ekf", ...
       "qw_ekf","qx_ekf","qy_ekf","qz_ekf", ...
       "ax_g","ay_g","az_g","gx_rads","gy_rads","gz_rads","mx_uT","my_uT","mz_uT", ...
       "ax_ned","ay_ned","az_ned","gx_ned","gy_ned","gz_ned","mx_ned","my_ned","mz_ned"];
NCOL_OUT = numel(hdr);
fmt = [repmat('%.9g,', 1, NCOL_OUT-1) '%.9g\n'];

fid = fopen(OUT_CSV, 'w');
if fid < 0, error('Cannot open %s for writing (open in Excel?).', OUT_CSV); end
cleanupFile = onCleanup(@() closeIfOpen(fid));
fprintf(fid, '%s\n', strjoin(hdr, ','));

lastMag  = INIT.m0_uT;
tPrevRaw = NaN; tWrap = 0; tFirst = NaN;
pending  = '';
nRows    = 0; nBad = 0;
lastDraw = tic;
for i = 1:3, for j = 1:3, hl(i,j).MaximumNumPoints = ceil(WINDOW_S * Fs * 1.5); end, end

while isvalid(fig) && ~get(stopBtn, 'Value')
    nb = s.NumBytesAvailable;
    if nb == 0, pause(0.005); drawnow limitrate; continue; end
    pending = [pending, char(read(s, nb, "char"))]; %#ok<AGROW>

    nlPos = find(pending == newline, 1, 'last');
    if isempty(nlPos), continue; end
    block   = pending(1:nlPos);
    pending = pending(nlPos+1:end);
    lines   = strtrim(splitlines(string(block)));
    lines   = lines(lines ~= "");

    % status / text lines (e.g. '# loop ...' from SHOW_STATS)
    info = lines(~startsWith(lines, "$"));
    for k = 1:numel(info), fprintf('%s\n', info(k)); end

    % data lines -> numbers
    dl = lines(startsWith(lines, "$,"));
    if isempty(dl), continue; end
    body = extractAfter(dl, 2);
    vals = sscanf(char(strjoin(body, ",")), '%f,');
    if numel(vals) == NCOL_IN * numel(body)
        D = reshape(vals, NCOL_IN, []).';
    else                                            % a corrupted line somewhere: parse one by one
        D = zeros(0, NCOL_IN);
        for k = 1:numel(body)
            v = sscanf(char(body(k)), '%f,');
            if numel(v) == NCOL_IN, D(end+1,:) = v.'; else, nBad = nBad + 1; end %#ok<AGROW>
        end
        if isempty(D), continue; end
    end

    % time: micros() wraps every 71.6 min
    tus = D(:,1);
    for k = 1:numel(tus)
        if ~isnan(tPrevRaw) && tus(k) < tPrevRaw, tWrap = tWrap + 2^32; end
        tPrevRaw = tus(k);
        tus(k) = tus(k) + tWrap;
    end
    if isnan(tFirst), tFirst = tus(1); end
    t_s = (tus - tFirst) * 1e-6;

    raw     = D(:,2:10);
    magFlag = uint8(D(:,11));
    ang     = D(:,12:20);    % rollT pitchT yawT rollCF pitchCF yawCF rollE pitchE yawE (deg)
    q       = D(:,21:24);
    [Sx, lastMag] = imu_convert(raw, magFlag, CAL, lastMag);

    OUT = [t_s, tus, raw, ...
           double(bitand(magFlag,1)>0), double(bitand(magFlag,2)>0), double(bitand(magFlag,4)>0), ...
           ang, q, Sx.acc_g, Sx.gyr_rads, Sx.mag_uT, Sx.acc_ned, Sx.gyr_ned, Sx.mag_ned];
    fprintf(fid, fmt, OUT.');
    nRows = nRows + size(OUT, 1);

    % live plot: angle i (roll/pitch/yaw), source j (trig/cf/ekf) -> column 3*(j-1)+i of ang
    for i = 1:3
        for j = 1:3
            addpoints(hl(i,j), t_s, ang(:, 3*(j-1)+i));
        end
    end
    if toc(lastDraw) > 0.05
        tn = t_s(end);
        for i = 1:3, xlim(ax(i), [max(0, tn - WINDOW_S), max(WINDOW_S, tn)]); end
        title(ax(1), sprintf('t = %.1f s   |   EKF  roll %.1f   pitch %.1f   yaw %.1f  deg   |   rows %d', ...
              tn, ang(end,7), ang(end,8), ang(end,9), nRows));
        drawnow limitrate;
        lastDraw = tic;
    end
    if t_s(end) >= MAX_RUN_S, break; end
end

%% ---------------- finish ----------------
clear cleanupFile                                    % closes data.csv
clear cleanupPort s                                  % closes the serial port
fprintf('\nSaved %d rows to %s (%d corrupted lines dropped). Calibration in %s.\n', nRows, OUT_CSV, nBad, CAL_MAT);
if isvalid(fig), set(statusTxt, 'String', sprintf('Stopped. %d rows saved to %s', nRows, OUT_CSV)); end

if nRows > 10
    imu_prepare_simulink(OUT_CSV, CAL_MAT);          % creates the From Workspace variables in the base workspace
end
end

%% ---------------- local functions ----------------
function CAL = parseCal(ln)
v = sscanf(extractAfter(ln, "#CAL,"), '%f,');
if numel(v) < 32, error('#CAL line has %d values, expected 32.', numel(v)); end
CAL.accelLSB   = v(1);   CAL.gyroLSB = v(2);   CAL.magLSB = v(3);
CAL.accelBias  = v(4:6).';                      % g
CAL.accelGain  = v(7:9).';
CAL.gyroBias   = v(10:12).';                    % deg/s
CAL.magASA     = v(13:15).';
CAL.magOffset  = v(16:18).';                    % uT (aligned axes)
CAL.magScale   = v(19:21).';
CAL.magQuality = v(22);
CAL.yawOff     = v(23);                         % deg, starting heading (Arduino convention)
CAL.logHz      = v(24);                         % 1000 / PRINT_MS
CAL.tau        = v(25);
CAL.sigG = v(26); CAL.sigB = v(27); CAL.sigA = v(28); CAL.sigM = v(29); CAL.sigYaw = v(30);
CAL.magYawOnly = v(31) > 0.5;
CAL.zeroYaw    = v(32) > 0.5;
end

function closeIfOpen(fid)
try, fclose(fid); catch, end
end

%% =========================================================================
%% 1. INITIALIZATION & SENSOR MODEL SETUP
%% =========================================================================
clc; clear; close all;

% Point to your downloaded video files
videoRGB = VideoReader('rgb_test.mp4');
videoThermal = VideoReader('thermal_test.mp4');

% Load files manually from your local directory to bypass internet issues
dataRGB = load('yolov8n.mat');
dataThermal = load('yolov8n_thermal.mat');

% Automatically extract the first variable inside the structure
fieldsRGB = struct2cell(dataRGB);
fieldsThermal = struct2cell(dataThermal);

% Initialize detectors
detectorRGB = yolov8ObjectDetector(fieldsRGB{1});
detectorThermal = yolov8ObjectDetector(fieldsThermal{1});

%% =========================================================================
%% 2. PROFESSIONAL DASHBOARD WINDOW SETUP (NEW CODE)
%% =========================================================================
% Create a maximized figure window with a clean dark theme
hFig = figure('Name', 'VTOL Alpine Search & Rescue - Sensor Suite Dashboard', ...
              'Color', [0.1, 0.1, 0.1], ... % Tactical Dark gray background
              'Units', 'normalized', ...
              'OuterPosition', [0.05, 0.05, 0.9, 0.9]); % Uses 90% of your screen

% Pre-create subplots to maintain a fixed layout and prevent window flickering
ax1 = subplot(1, 2, 1); 
ax2 = subplot(1, 2, 2);

%% =========================================================================
%% 3. MAIN PROCESSING & AI CORE LOOP
%% =========================================================================
while hasFrame(videoRGB) && hasFrame(videoThermal)
    
    % Read the current frame from each independent video source
    frameRGB = readFrame(videoRGB);
    frameThermal = readFrame(videoThermal);
    
    % Run independent detections
    [boxesRGB, scoresRGB, labelsRGB] = detect(detectorRGB, frameRGB);
    [boxesThermal, scoresThermal, labelsThermal] = detect(detectorThermal, frameThermal);
    
    %% --- Process RGB Stream Coordinates ---
    %% --- Process RGB Stream Coordinates (Multi-Target tracking) ---
    idxRGB = find(labelsRGB == "person");
    if ~isempty(idxRGB)
        % Loop through EVERY detected person instead of just picking one
        for i = 1:length(idxRGB)
            currentIdx = idxRGB(i);
            boxRGB = boxesRGB(currentIdx, :);
            
            % Calculate Center Coordinates for this specific person
            cX_RGB = boxRGB(1) + (boxRGB(3) / 2);
            cY_RGB = boxRGB(2) + (boxRGB(4) / 2);
            
            % Generate a unique label string for this individual
            txt = sprintf('RGB Person #%d | X:%.1f, Y:%.1f', i, cX_RGB, cY_RGB);
            
            % Overwrite the frame with the new annotation layer cumulative boxes
            frameRGB = insertObjectAnnotation(frameRGB, 'rectangle', boxRGB, txt, 'Color', 'cyan', 'LineWidth', 3);
        end
    end
    
    %% --- Process Thermal Stream Coordinates ---
    %% --- Process Thermal Stream Coordinates (Multi-Target tracking) ---
    idxThermal = find(labelsThermal == "person");
    if ~isempty(idxThermal)
        % Loop through EVERY detected person in thermal spectrum
        for j = 1:length(idxThermal)
            currentIdxT = idxThermal(j);
            boxThermal = boxesThermal(currentIdxT, :);
            
            % Calculate Center Coordinates for this heat signature
            cX_Thermal = boxThermal(1) + (boxThermal(3) / 2);
            cY_Thermal = boxThermal(2) + (boxThermal(4) / 2);
            
            txtT = sprintf('Thermal Heat #%d | X:%.1f, Y:%.1f', j, cX_Thermal, cY_Thermal);
            frameThermal = insertObjectAnnotation(frameThermal, 'rectangle', boxThermal, txtT, 'Color', 'magenta', 'LineWidth', 3);
        end
    end
    
    %% =========================================================================
    %% 4. PROFESSIONAL DASHBOARD RENDER LAYER (NEW CODE)
    %% =========================================================================
    
    % --- Stream 1 UI Display: RGB ---
    imshow(frameRGB, 'Parent', ax1);
    title(ax1, 'PRIMARY OPTICAL STREAM (RGB)', ...
          'Color', [0.8, 0.9, 1.0], 'FontSize', 14, 'FontWeight', 'bold', 'FontName', 'Helvetica');
    ax1.Position = [0.03, 0.08, 0.45, 0.78]; % Force wide stretching, drop empty padding
    
    % --- Stream 2 UI Display: Thermal ---
    imshow(frameThermal, 'Parent', ax2);
    title(ax2, 'INFRARED THERMAL STREAM (LWIR)', ...
          'Color', [1.0, 0.6, 0.2], 'FontSize', 14, 'FontWeight', 'bold', 'FontName', 'Helvetica');
    ax2.Position = [0.52, 0.08, 0.45, 0.78]; % Force wide stretching, drop empty padding

    % --- Main Dashboard Top Header Banner ---
    if ~isempty(idxRGB) || ~isempty(idxThermal)
         statusText = '⚠️ TARGET DETECTED - PARALLEL VALIDATION ACTIVE';
         bannerColor = [1.0, 0.3, 0.3]; % Threat Red/Orange
    else
         statusText = '🛰️ SYSTEM STATUS: SCANNING ALPINE TERRAIN... NO TARGETS';
         bannerColor = [0.4, 0.8, 0.4]; % Clean Tactical Green
    end
    
    sgtitle(statusText, 'Color', bannerColor, 'FontSize', 22, 'FontWeight', 'bold', 'FontName', 'Helvetica');

    % Flush graphic buffer to play smoothly
    drawnow; 
end
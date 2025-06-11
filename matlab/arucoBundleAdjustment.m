function [refinedCameraPoses, refinedWorldPoints, reprojectionErrors] = arucoBundleAdjustment(images, intrinsics, markerSize, markerFamily)
%ARUCOBUNDLEADJUSTMENT Performs bundle adjustment using ArUco markers 0 and 1.
%
%   [refinedCameraPoses, refinedWorldPoints, reprojectionErrors] = ...
%       arucoBundleAdjustment(images, intrinsics, markerSize, markerFamily)
%
%   Inputs:
%     images       : A 1xN cell array, where N is the number of cameras.
%                    Each cell contains an image (grayscale or RGB).
%     intrinsics   : A cameraIntrinsics object if all N cameras have the
%                    same intrinsics, or a 1xN array of cameraIntrinsics
%                    objects if each camera has unique intrinsics.
%     markerSize   : Scalar, the real-world side length of the ArUco markers
%                    (e.g., in millimeters or meters). This must be consistent.
%     markerFamily : String, the ArUco marker family (e.g., "DICT_4X4_1000").
%
%   Outputs:
%     refinedCameraPoses : A table of refined camera poses (rigidtform3d objects).
%     refinedWorldPoints : M-by-3 matrix of refined 3D world coordinates
%                          for the corners of ArUco markers 0 and 1.
%     reprojectionErrors : A vector of mean reprojection errors for each
%                          refined 3D world point.

% Validate inputs
numCameras = numel(images);

if isa(intrinsics, 'cameraIntrinsics')
    % If a single intrinsics object is provided, assume it's for all cameras
    cameraIntrinsicsArray = repmat(intrinsics, 1, numCameras);
elseif iscell(intrinsics) && numel(intrinsics) == numCameras && all(cellfun(@(x) isa(x, 'cameraIntrinsics'), intrinsics))
    % If a cell array of intrinsics is provided, convert to array
    cameraIntrinsicsArray = [intrinsics{:}];
elseif ~isa(intrinsics, 'cameraIntrinsics') || numel(intrinsics) ~= numCameras
    error('arucoBundleAdjustment:InvalidIntrinsics', ...
          'Intrinsics must be a single cameraIntrinsics object or a 1xN array of cameraIntrinsics objects matching the number of images.');
end

% Define the world coordinates of the ArUco marker corners (assuming Z=0 for planar markers)
% Marker 0 corners (bottom-left, bottom-right, top-right, top-left)
% Origin of marker 0 is at (0,0,0) for its own coordinate system
marker0_world_pts = [0,          0,          0;
                     markerSize, 0,          0;
                     markerSize, markerSize, 0;
                     0,          markerSize, 0];

% Marker 1 corners (assuming it's placed next to marker 0, e.g., to its right)
% You need to define the relative pose of marker 1 to marker 0.
% For simplicity, let's assume marker 1 is at [markerSize*1.5, 0, 0] relative to marker 0's origin.
% Adjust this based on your physical setup!
marker1_offset = [markerSize*1.5, 0, 0];
marker1_world_pts = marker0_world_pts + marker1_offset;

% Combine world points for both markers
% We assign IDs to these 3D points. Let's say:
% Corners of marker 0: ID 1, 2, 3, 4
% Corners of marker 1: ID 5, 6, 7, 8
world_points_3d_known = [marker0_world_pts; marker1_world_pts];

% Initialize variables for bundle adjustment
vSet = imageviewset; % Stores camera poses and view information
pointTracks = pointTrack.empty(); % Stores 2D observations for each 3D point

% Store detected marker corners and their IDs for each view
allDetectedImagePoints = cell(numCameras, 1);
allDetectedMarkerIDs = cell(numCameras, 1);
allPoseEstimates = cell(numCameras, 1); % To store initial camera poses

fprintf('Detecting ArUco markers and estimating initial camera poses...\n');

% Loop through each image to detect markers and get initial poses
for i = 1:numCameras
    img = images{i};
    currentIntrinsics = cameraIntrinsicsArray(i);

    % Detect ArUco markers and get their poses
    % We assume the input images are already undistorted or that readArucoMarker handles it.
    % If your images are distorted and you want bundleAdjustment to handle it,
    % ensure intrinsics includes distortion coefficients and set PointsUndistorted=false.
    [ids, locs, poses] = readArucoMarker(img, markerFamily, currentIntrinsics, markerSize, ...
                                         'RefineCorners', true);

    % Check if both markers 0 and 1 are detected
    detectedMarker0 = ismember(0, ids);
    detectedMarker1 = ismember(1, ids);

    if ~detectedMarker0 || ~detectedMarker1
        warning('arucoBundleAdjustment:MissingMarkers', ...
                'Markers 0 and/or 1 not detected in image %d. This view will be skipped for bundle adjustment initialization.', i);
        % Skip this view if essential markers are missing
        continue;
    end

    % Extract corners for marker 0 and marker 1
    idx0 = find(ids == 0);
    idx1 = find(ids == 1);

    corners0 = locs{idx0(1)}; % Assuming unique markers, take the first detection
    corners1 = locs{idx1(1)};

    % Store detected 2D points for bundle adjustment
    % Order: marker 0 corners (BL, BR, TR, TL), then marker 1 corners (BL, BR, TR, TL)
    % IMPORTANT: The order of corners returned by readArucoMarker is
    % BottomLeft, BottomRight, TopRight, TopLeft. This matches our
    % definition of world_points_3d_known.
    currentImagePoints = [corners0; corners1];
    allDetectedImagePoints{i} = currentImagePoints;

    % Store IDs (for tracking 3D points)
    currentMarkerIDs = [0 0 0 0 1 1 1 1]'; % Corresponding marker IDs for each corner point
    allDetectedMarkerIDs{i} = currentMarkerIDs;

    % Get the initial pose for this camera using one of the detected markers
    % Using the pose of marker 0 to get initial camera pose.
    % The 'poses' output from readArucoMarker is the transformation from marker frame to camera frame.
    % We want the transformation from world frame to camera frame.
    % If marker 0 is at the world origin, its pose (T_marker0_cam) is effectively the camera pose (T_world_cam).
    % However, the rigidtform3d object represents T_camera_world.
    % So, if poses is T_marker_camera (where marker is at world origin), we need T_world_camera.
    % cameraPose = rigidtform3d(R_cam_world, t_cam_world)
    % Aruco pose is rigidtform3d object representing T_marker_camera (from marker to camera)
    % camera_pose_from_marker = poses(idx0(1)); % T_marker0_camera
    % The camera's absolute pose (T_world_camera) is the inverse of the pose from camera to world (T_camera_world).
    % The 'poses' output from readArucoMarker is *from marker to camera*.
    % So, T_camera_marker = invert(poses(idx0(1)))
    % If marker0 is at the world origin, then T_camera_world = T_camera_marker0
    initialCamPose = invert(poses(idx0(1))); % T_camera_world for this camera
    allPoseEstimates{i} = initialCamPose;

    % Add view to view set
    if i == 1
        % For the first camera, its pose is identity (origin of the world coordinate system)
        % This is a common practice in SfM to fix the coordinate system.
        % The poses estimated from ArUco are relative to the marker, so we need to
        % adjust subsequent camera poses relative to the first camera's estimated pose.
        vSet = addView(vSet, i, rigidtform3d(), Points=imageSet.empty()); % Placeholder for now, points added later
    else
        % For subsequent cameras, add their estimated pose relative to the first camera
        % This relative transformation needs to be correctly chained.
        % For simplicity, we directly use the ArUco estimated pose for each camera
        % assuming the *marker's* world coordinates are fixed, thus the camera poses
        % are already in a consistent world frame based on marker 0.
        vSet = addView(vSet, i, initialCamPose, Points=imageSet.empty()); % Placeholder
    end
end

% Filter out cameras that didn't detect both markers
validCameraIndices = find(~cellfun(@isempty, allDetectedImagePoints));
numValidCameras = numel(validCameraIndices);

if numValidCameras < 2
    error('arucoBundleAdjustment:NotEnoughViews', ...
          'At least two views are required for bundle adjustment. Only %d views had both markers 0 and 1 visible.', numValidCameras);
end

% Build pointTracks for bundle adjustment
% We will create 8 pointTracks, one for each corner of marker 0 and marker 1.
% We map the 3D points (corners) to the 2D observations.
pointTrackMap = containers.Map('KeyType', 'double', 'ValueType', 'any');

% Initialize pointTrack objects for each of the 8 corner points
for ptIdx = 1:size(world_points_3d_known, 1)
    pointTrackMap(ptIdx) = pointTrack();
end

for k = 1:numValidCameras
    viewID = validCameraIndices(k);
    currentImagePoints = allDetectedImagePoints{viewID};
    currentIntrinsics = cameraIntrinsicsArray(viewID);

    for ptIdx = 1:size(world_points_3d_known, 1) % Loop through the 8 known 3D points
        % The point in currentImagePoints corresponds directly to world_points_3d_known
        % (e.g., row 1 of currentImagePoints is BL of marker 0, row 5 is BL of marker 1)
        point2D = currentImagePoints(ptIdx, :);

        % Add this observation to the corresponding pointTrack
        pointTrackMap(ptIdx) = addPoint(pointTrackMap(ptIdx), viewID, point2D);
    end

    % Update the imageviewset with the actual observed points for each view
    % (This step is important for bundleAdjustment when using vSet/wpSet)
    % Extract all observed 2D points for this view (all 8 corners)
    vSet = updateView(vSet, viewID, rigidtform3d(), Points=allDetectedImagePoints{viewID});
end

% Convert map to array of pointTrack objects
allPointTracks = cell2mat(values(pointTrackMap));

% Initialize initial camera poses for bundle adjustment
% We need to create a table of initial camera poses from allPoseEstimates
initialCameraPosesTable = table('Size', [numValidCameras, 2], ...
                                'VariableTypes', {'double', 'rigidtform3d'}, ...
                                'VariableNames', {'ViewId', 'AbsolutePose'});

for k = 1:numValidCameras
    viewID = validCameraIndices(k);
    initialCameraPosesTable.ViewId(k) = viewID;
    initialCameraPosesTable.AbsolutePose(k) = allPoseEstimates{viewID};
end

% Ensure the first camera's pose is fixed to establish the global coordinate system
% ArUco marker 0 is at the origin, so the camera viewing it is the reference.
% We explicitly fix the pose of the view with ID 1 (assuming it detected the markers)
fixedViewIDs = [];
if ~isempty(validCameraIndices) && validCameraIndices(1) == 1
    fixedViewIDs = 1; % Fix the pose of the first camera if it's valid
end

fprintf('Running bundle adjustment...\n');

% Run bundle adjustment
% We are using the known 3D world points of the ArUco markers.
% So, we fix these 3D points during optimization and only refine camera poses.
% This is more akin to camera calibration with known points.
% If you wanted to refine the marker's 3D positions as well (e.g., if their
% precise positions were uncertain), you would not use FixedPointIDs.
[refinedWorldPoints, refinedCameraPoses, reprojectionErrors] = ...
    bundleAdjustment(world_points_3d_known, allPointTracks, ...
                     initialCameraPosesTable, cameraIntrinsicsArray, ...
                     'FixedPointIDs', (1:size(world_points_3d_known,1)), ... % Fix all 8 marker corner points
                     'FixedViewIDs', fixedViewIDs, ... % Fix the first camera's pose
                     'PointsUndistorted', true, ... % Assumes images are undistorted
                     'Verbose', true);

fprintf('Bundle adjustment completed.\n');

end
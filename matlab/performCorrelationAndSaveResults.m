function performCorrelationAndSaveResults(videoSignals, videoFilePaths, allVideoFrameRates, allDetections, submitted_cameras)
    if isempty(videoSignals) || numel(videoSignals) < 2
        disp('Not enough video signals to perform correlation.');
        return;
    end
    disp('--- Normalizing signal lengths ---');
    maxLength = 0;
    for k = 1:length(videoSignals)
        if length(videoSignals{k}) > maxLength
            maxLength = length(videoSignals{k});
        end
    end

    % Pad with empty structs for transform signals
    for k = 1:length(videoSignals)
        currentLength = length(videoSignals{k});
        if currentLength < maxLength
            pad = repmat({struct('rvec', [], 'tvec', [])}, 1, maxLength - currentLength);
            videoSignals{k} = [videoSignals{k}, pad];
            fprintf('  Padded signal for %s from %d to %d frames.\\n', videoFilePaths{k}, currentLength, maxLength);
        end
    end

    reference_video_index = 1;

    correlation_frame_rate = 0;
    if ~isempty(allVideoFrameRates)
        uniqueFrameRates = unique(allVideoFrameRates);
        if numel(uniqueFrameRates) > 1
            warning('Correlator:MultipleFrameRates', ...
                'Multiple frame rates detected among videos: %s. Using the first one (%.2f fps) for correlation. Ensure this is appropriate.', ...
                mat2str(uniqueFrameRates), uniqueFrameRates(1));
        end
        correlation_frame_rate = uniqueFrameRates(1); % Use the first unique frame rate
    else
        warning('Correlator:NoFrameRateForCorrelation', 'Could not determine frame rate for any video. Assuming default of 30 fps for CorrelationCalculator.');
        correlation_frame_rate = 30.0; % Default if none determined
    end

    % --- Extract translation and rotation signals for correlation ---
    translationSignals = {};
    rotationSignals = {};
    for k = 1:length(videoSignals)
        transforms = videoSignals{k};
        tvecs = nan(3, maxLength);
        qvecs = nan(4, maxLength);
        for f = 1:maxLength
            t = transforms{f}.tvec;
            r = transforms{f}.rvec;
            if ~isempty(t)
                tvecs(:,f) = t(:);
            end
            if ~isempty(r)
                q = rotm2quat(rotationVectorToMatrix(r(:)'));
                qvecs(:,f) = q(:);
            end
        end
        translationSignals{k} = tvecs;
        rotationSignals{k} = qvecs;
    end

    % --- Compute difference signals with respect to reference ---
    refT = translationSignals{reference_video_index};
    refQ = rotationSignals{reference_video_index};
    diffTranslationSignals = {};
    cosineSimSignals = {};
    for k = 1:length(videoSignals)
        if k == reference_video_index
            diffTranslationSignals{k} = zeros(1, maxLength);
            cosineSimSignals{k} = ones(1, maxLength);
            continue;
        end
        tvecs = translationSignals{k};
        qvecs = rotationSignals{k};
        diffT = nan(1, maxLength);
        cosSim = nan(1, maxLength);
        for f = 1:maxLength
            if all(~isnan(tvecs(:,f))) && all(~isnan(refT(:,f)))
                diffT(f) = norm(tvecs(:,f) - refT(:,f));
            else
                diffT(f) = NaN;
            end
            if all(~isnan(qvecs(:,f))) && all(~isnan(refQ(:,f)))
                % Cosine similarity for quaternions
                cosSim(f) = abs(dot(qvecs(:,f), refQ(:,f)) / (norm(qvecs(:,f)) * norm(refQ(:,f))));
            else
                cosSim(f) = NaN;
            end
        end
        diffTranslationSignals{k} = diffT;
        cosineSimSignals{k} = cosSim;
    end

    % --- Call CorrelationCalculator on translation and rotation signals ---
    try
        [delays_translation, align_translation] = CorrelationCalculator(diffTranslationSignals, reference_video_index, correlation_frame_rate);
        [delays_rotation, align_rotation] = CorrelationCalculator(cosineSimSignals, reference_video_index, correlation_frame_rate);

        disp('--- Correlation Results (Translation) ---');
        disp(delays_translation);
        disp('--- Correlation Results (Rotation Cosine Similarity) ---');
        disp(delays_rotation);

        assignin('base', 'correlation_delays_translation', delays_translation);
        assignin('base', 'correlation_delays_rotation', delays_rotation);

        % Save all results to .mat file
        resultsToSave = struct(...
            'all_aruco_detections', allDetections, ...
            'submitted_camera_configs', submitted_cameras, ...
            'correlation_delays_translation', delays_translation, ...
            'correlation_delays_rotation', delays_rotation, ...
            'correlated_video_paths', {videoFilePaths}, ...
            'correlation_frame_rate', correlation_frame_rate ...
            );
        save('aruco_detection_results.mat', '-struct', 'resultsToSave');
        disp('All detection and correlation results saved to aruco_detection_results.mat');

    catch ME_correlate
        fprintf('Error during CorrelationCalculator execution: %s\\n', ME_correlate.message);
        fprintf('Stack trace:\\n');
        errStack = ME_correlate.stack;
        for k_err=1:length(errStack)
            fprintf('  File: %s, Name: %s, Line: %d\\n', errStack(k_err).file, errStack(k_err).name, errStack(k_err).line);
        end
        disp('Correlation could not be completed. Saving detection results only.');
        % Save detection results if correlation failed
        try
            if exist('aruco_detection_results.mat', 'file')
                save('aruco_detection_results.mat', 'allDetections', 'submitted_cameras', '-append');
            else
                save('aruco_detection_results.mat', 'allDetections', 'submitted_cameras');
            end
            disp('Detection results saved/appended to aruco_detection_results.mat');
        catch ME_save_fallback
            disp('Could not save detection results to .mat file after correlation error:');
            disp(ME_save_fallback.message);
        end
    end
end

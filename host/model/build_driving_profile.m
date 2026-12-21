classdef (Abstract) build_driving_profile
%BUILD_DRIVING_PROFILE Ingestion, chained assembly, and preview forecasting of driving profiles.
%   BUILD_DRIVING_PROFILE loads standard EPA/WLTP cycle .mat files, chains
%   multi-cycle trips, tiles repeated missions, and computes causal rolling
%   mean power forecasts for online preview.
%
%   Static Methods:
%     load     - Load and validate a cycle or '+' chained cycle structure
%     forecast - Rolling mean power forecast over a future sample window
%     repeat   - Repeat a cycle N times into a continuous mission profile

    methods (Static)
        function profile = load(name_or_struct)
            %LOAD Load and validate a project driving profile or profile chain.
            %   PROFILE = LOAD(NAME_OR_STRUCT) accepts a profile name (e.g. 'US06',
            %   'LA92', 'HWFET+UDDS'), a scalar struct with Power, Speed, Time,
            %   or a string scalar. Multi-cycle chains with '+' are concatenated
            %   omitting redundant boundary samples.
            if ischar(name_or_struct) || (isstring(name_or_struct) && isscalar(name_or_struct))
                name = char(name_or_struct);
                parts = strsplit(name, '+');
                root = fileparts(fileparts(mfilename('fullpath')));
                power = cell(size(parts)); speed = cell(size(parts));
                for k = 1:numel(parts)
                    path = fullfile(root, 'Data', 'Driving profiles', [parts{k} '.mat']);
                    loaded = load(path);
                    if ~isfield(loaded, parts{k})
                        error('build_driving_profile:MissingProfileVariable', ...
                            'Profile file %s does not contain variable %s.', path, parts{k});
                    end
                    prof_k = loaded.(parts{k});
                    build_driving_profile.validate(prof_k);
                    if numel(parts) > 1
                        power{k} = reshape(prof_k.Power(1:end-1), 1, []);
                        speed{k} = reshape(prof_k.Speed(1:end-1), 1, []);
                    else
                        profile = prof_k;
                    end
                end
                if numel(parts) > 1
                    profile = struct('Power', [power{:}], 'Speed', [speed{:}], ...
                        'Time', 0:sum(cellfun(@numel, power))-1);
                end
            elseif isstruct(name_or_struct) && isscalar(name_or_struct)
                profile = name_or_struct;
            else
                error('build_driving_profile:InvalidProfile', ...
                    'Profile must be a name or a scalar struct with Power, Speed, and Time.');
            end
            build_driving_profile.validate(profile);
        end

        function f = forecast(P, window)
            %FORECAST Mean of the next WINDOW samples of a power profile.
            %   F = FORECAST(P, WINDOW) returns, for every sample k, the mean of
            %   P(k:k+WINDOW-1). The profile is padded with zeros beyond the trip end
            %   (vehicle at rest), so the forecast decays to zero over the last WINDOW
            %   samples. F has the same size as P.
            if ~isvector(P)
                error('build_driving_profile:InvalidInput', 'P must be a vector.');
            end
            row = reshape(P, 1, []);
            N = numel(row);
            c = [0, cumsum([row, zeros(1, window)])];
            f = (c((1:N) + window) - c(1:N)) / window;
            f = reshape(f, size(P));
        end

        function repeated = repeat(base, count)
            %REPEAT Chain COUNT copies of a drive cycle into a continuous mission.
            %   REPEATED = REPEAT(BASE, COUNT) tiles the base driving profile
            %   without repeating the duplicate boundary endpoints.
            power = repmat(reshape(base.Power(1:end-1), 1, []), 1, count);
            speed = repmat(reshape(base.Speed(1:end-1), 1, []), 1, count);
            repeated = struct('Power', power, 'Speed', speed, 'Time', 0:numel(power)-1);
        end

        function validate(profile)
            %VALIDATE Validate required fields and dimensions of a profile struct.
            required = {'Power', 'Speed', 'Time'};
            for k = 1:numel(required)
                if ~isfield(profile, required{k})
                    error('build_driving_profile:InvalidProfile', ...
                        'Profile is missing required field %s.', required{k});
                end
            end
            if numel(profile.Power) ~= numel(profile.Speed) || numel(profile.Power) ~= numel(profile.Time)
                error('build_driving_profile:InvalidProfile', ...
                    'Power, Speed, and Time must have equal lengths.');
            end
        end
    end
end

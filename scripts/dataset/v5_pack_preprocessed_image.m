function [metrics, payload] = v5_pack_preprocessed_image( ...
    image_path, output_path, fallback_python, fallback_script, ...
    fallback_pillow_version, fallback_script_sha256)
%V5_PACK_PREPROCESSED_IMAGE Exact MATLAB-reference V5 image payload.
%
% The host-side contract is deliberately limited to image preprocessing and
% packing.  All Stage1/2/3/4, GAP, head and Top-5 work remains in PL.  This
% function mirrors Spikformer_core.m exactly: MATLAB bicubic imresize, center
% crop, ImageNet normalization, signed Q6 round/saturate, then packs sixteen
% RGB pixels into each 64-byte little-endian DDR record (480 used bits).

arguments
    image_path (1,1) string
    output_path (1,1) string
    fallback_python (1,1) string = ""
    fallback_script (1,1) string = ""
    fallback_pillow_version (1,1) string = ""
    fallback_script_sha256 (1,1) string = ""
end

[img, fallback] = read_rgb_image_with_fallback( ...
    image_path, fallback_python, fallback_script, ...
    fallback_pillow_version, fallback_script_sha256);
[height, width, ~] = size(img);
scale = 256 / min(height, width);
new_height = round(height * scale);
new_width = round(width * scale);
img = imresize(img, [new_height, new_width], 'bicubic');

crop_size = 224;
height_start = floor((new_height - crop_size) / 2) + 1;
width_start = floor((new_width - crop_size) / 2) + 1;
img = img(height_start:height_start + crop_size - 1, ...
          width_start:width_start + crop_size - 1, :);
img = single(img) / 255.0;
mean_value = reshape([0.485, 0.456, 0.406], [1, 1, 3]);
std_value = reshape([0.229, 0.224, 0.225], [1, 1, 3]);
img = (img - mean_value) ./ std_value;
img = permute(img, [3, 1, 2]);
x = reshape(img, [1, 3, 224, 224]);

unclipped = round(double(x) * 64);
q6 = min(max(unclipped, -512), 511);
payload = zeros(200704, 1, 'uint8');
for record = 0:3135
    record_base = record * 64;
    for slot = 0:15
        pixel = record * 16 + slot;
        row = floor(pixel / 224) + 1;
        column = mod(pixel, 224) + 1;
        for channel = 0:2
            value_u10 = uint64(mod(int64(q6(1, channel + 1, row, column)), 1024));
            bit_position = slot * 30 + channel * 10;
            byte_position = floor(bit_position / 8);
            bit_offset = mod(bit_position, 8);
            shifted = bitshift(value_u10, bit_offset);
            for byte_lane = 0:2
                destination = record_base + byte_position + byte_lane + 1;
                payload(destination) = bitor(payload(destination), ...
                    uint8(bitand(bitshift(shifted, -8 * byte_lane), 255)));
            end
        end
    end
end

% The upper 32 bits of every 512-bit record are padding and must remain zero.
for record = 0:3135
    if any(payload(record * 64 + (61:64)) ~= 0)
        error('V5:ImagePackPadding', ...
              'nonzero padding in record %d', record);
    end
end

if strlength(output_path) > 0
    output_parent = fileparts(output_path);
    if strlength(output_parent) > 0 && ~isfolder(output_parent)
        mkdir(output_parent);
    end
    file_id = fopen(output_path, 'w', 'ieee-le');
    if file_id < 0
        error('V5:ImagePackOpen', 'cannot open output: %s', output_path);
    end
    cleanup = onCleanup(@() fclose(file_id)); %#ok<NASGU>
    written = fwrite(file_id, payload, 'uint8');
    if written ~= numel(payload)
        error('V5:ImagePackWrite', ...
              'short payload write: %d/%d', written, numel(payload));
    end
end

metrics = struct( ...
    'format', 'v5-preprocessed-image-payload-v1', ...
    'source_image', char(image_path), ...
    'output_path', char(output_path), ...
    'records', 3136, ...
    'bytes', numel(payload), ...
    'q6_min', min(q6, [], 'all'), ...
    'q6_max', max(q6, [], 'all'), ...
    'saturation_count', nnz(unclipped < -512 | unclipped > 511), ...
    'cmyk_fallback_used', fallback.used, ...
    'fallback_python_executable', fallback.python_executable, ...
    'fallback_pillow_version', fallback.pillow_version, ...
    'fallback_script_sha256', fallback.script_sha256, ...
    'preprocess', ['MATLAB bicubic shorter-side-256; center-crop-224; ' ...
                   'ImageNet mean/std; signed Q6']);
end


function [img, fallback] = read_rgb_image_with_fallback( ...
    image_path, fallback_python, fallback_script, ...
    fallback_pillow_version, fallback_script_sha256)
fallback = struct( ...
    'used', false, ...
    'python_executable', char(fallback_python), ...
    'pillow_version', char(fallback_pillow_version), ...
    'script_sha256', char(fallback_script_sha256));
try
    img = imread(image_path);
catch exception
    if contains(lower(exception.message), 'cmyk')
        [img, fallback] = read_cmyk_with_python( ...
            image_path, fallback_python, fallback_script, ...
            fallback_pillow_version, fallback_script_sha256);
    else
        rethrow(exception);
    end
end
if ndims(img) == 2
    img = repmat(img, [1, 1, 3]);
elseif size(img, 3) > 3
    img = img(:, :, 1:3);
end
end


function [img, fallback] = read_cmyk_with_python( ...
    image_path, fallback_python, fallback_script, ...
    fallback_pillow_version, fallback_script_sha256)
if any(strlength([fallback_python, fallback_script, ...
                  fallback_pillow_version, fallback_script_sha256]) == 0)
    error('V5:CMYKContract', ...
          'CMYK input requires an explicit Python/Pillow/script contract');
end
if ~isfile(fallback_python) || ~isfile(fallback_script)
    error('V5:CMYKContract', ...
          'CMYK fallback executable or script does not exist');
end
temporary_png = [tempname, '.png'];
cleanup = onCleanup(@() cleanup_temp_file(temporary_png)); %#ok<NASGU>
command = strjoin([ ...
    shell_argument(fallback_python), ...
    shell_argument(fallback_script), ...
    "--input", shell_argument(image_path), ...
    "--output", shell_argument(string(temporary_png)), ...
    "--expected-python-executable", shell_argument(fallback_python), ...
    "--expected-pillow-version", shell_argument(fallback_pillow_version), ...
    "--expected-script-sha256", shell_argument(fallback_script_sha256)], " ");
[status, text] = system(command);
if status ~= 0 || ~isfile(temporary_png)
    error('V5:CMYKConvert', 'CMYK conversion failed: %s', strtrim(text));
end
match = regexp(text, ...
    'V5_CMYK_FALLBACK_PASS (\{[^\r\n]+\})', 'tokens', 'once');
if isempty(match)
    error('V5:CMYKProvenance', ...
          'CMYK converter did not emit provenance: %s', strtrim(text));
end
reported = jsondecode(match{1});
if ~same_path(reported.python_executable, fallback_python) || ...
        ~strcmp(char(reported.pillow_version), char(fallback_pillow_version)) || ...
        ~strcmp(char(reported.script_sha256), char(fallback_script_sha256))
    error('V5:CMYKProvenance', ...
          'CMYK converter provenance differs from the locked contract');
end
fprintf('%s', text);
img = imread(temporary_png);
fallback = struct( ...
    'used', true, ...
    'python_executable', char(reported.python_executable), ...
    'pillow_version', char(reported.pillow_version), ...
    'script_sha256', char(reported.script_sha256));
end


function argument = shell_argument(value)
value = string(value);
if contains(value, '"') || contains(value, newline) || contains(value, char(13))
    error('V5:CMYKArgument', 'unsafe character in CMYK fallback argument');
end
argument = '"' + value + '"';
end


function equal = same_path(left, right)
left = strrep(char(left), '/', '\');
right = strrep(char(right), '/', '\');
equal = strcmpi(left, right);
end


function cleanup_temp_file(temporary_png)
if isfile(temporary_png), delete(temporary_png); end
end

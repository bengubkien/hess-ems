classdef pil_link < handle
%PIL_LINK PC side of the binary link to the DA-PMP firmware (docs/protocol.md).
%   L = PIL_LINK(PORT, BAUD) opens the serial port (defaults "COM3", 921600; 8N1) and
%   clears both buffers. The link is request/response: every method sends one frame and
%   waits for the one reply. Deleting the object (or clearing the last reference) closes
%   the port.
%
%   Frame: sync(1) cmd(1) len(2, little-endian) payload(len) crc(2, little-endian), with
%   the CRC-16/CCITT-FALSE over cmd, len and payload. The PC sends sync 0xA5, the board
%   0x5A. All numbers are little-endian; floats are IEEE 754 binary32.
%
%   Methods
%     request(cmd, payload)   raw exchange, returns the reply payload (uint8 row)
%     info()                  build and clock text of the firmware (char)
%     ocv(soc)                cell OCV (single)
%     lut(q), nn(q)           co-state lambda_SC for a clamped query q (4 values, single)
%     step(in, src, want_h)   one controller step; struct with idx (int32, 0-based),
%                             fallback (int32), lambda, p_bat_w (single), cycles (uint32,
%                             DWT cycles of the timed call) and h (1x101 single, or [])
%
%   PIL_LINK.CRC16(BYTES) is the checksum alone; its check value for the ASCII string
%   '123456789' is 0x29B1.

    properties (SetAccess = private)
        port        % serial port name
        baud        % baud rate
    end

    properties (Access = private)
        sp          % serialport object
    end

    properties (Constant, Access = private)
        CRC_TABLE = pil_link.make_crc_table();    % 1x256 double, entry i+1 is the CRC of byte i
        SYNC_REQ = 165;                           % 0xA5
        SYNC_RSP = 90;                            % 0x5A
        RSP_ERROR = 255;                          % 0xFF
        MAX_PAYLOAD = 1024;
        MAX_SYNC_SCAN = 2048;                     % bytes skipped while looking for the sync
        ERROR_NAMES = {'CRC', 'LENGTH', 'COMMAND', 'INCONSISTENT', 'ARGUMENT'};
    end

    methods
        function obj = pil_link(port, baud)
            if nargin < 1, port = "COM3"; end
            if nargin < 2, baud = 921600; end
            [~, ~, endian] = computer;
            if endian ~= 'L'
                error('pil_link:endian', 'The link packs little-endian numbers with typecast; this machine is big-endian.');
            end
            pil_link.selfcheck();
            obj.port = string(port);
            obj.baud = baud;
            obj.sp = serialport(obj.port, baud, 'Timeout', 2);
            flush(obj.sp);
        end

        function delete(obj)
            if ~isempty(obj.sp)
                try
                    flush(obj.sp);
                catch
                end
                obj.sp = [];    % dropping the last reference closes the port
            end
        end

        function reply = request(obj, cmd, payload)
            %REQUEST Send one command and return the payload of its reply (uint8 row).
            if nargin < 3, payload = uint8([]); end
            payload = reshape(uint8(payload), 1, []);
            len = numel(payload);
            if len > pil_link.MAX_PAYLOAD
                error('pil_link:payload', 'Payload of %d bytes exceeds the limit of %d.', len, pil_link.MAX_PAYLOAD);
            end
            body = [uint8(cmd), typecast(uint16(len), 'uint8'), payload];
            crc = pil_link.crc16(body);
            write(obj.sp, [uint8(pil_link.SYNC_REQ), body, typecast(crc, 'uint8')], 'uint8');

            % Skip to the sync byte (anything before it is stale data from an earlier frame).
            skipped = 0;
            while true
                b = obj.read_bytes(1);
                if b == pil_link.SYNC_RSP
                    break
                end
                skipped = skipped + 1;
                if skipped >= pil_link.MAX_SYNC_SCAN
                    obj.resync();
                    error('pil_link:sync', 'No reply sync byte in %d bytes.', skipped);
                end
            end

            hdr = obj.read_bytes(3);
            rcmd = hdr(1);
            rlen = double(typecast(hdr(2:3), 'uint16'));
            if rlen > pil_link.MAX_PAYLOAD
                obj.resync();
                error('pil_link:protocol', 'Reply length %d exceeds the limit of %d.', rlen, pil_link.MAX_PAYLOAD);
            end
            rest = obj.read_bytes(rlen + 2);
            reply = rest(1:rlen);
            crc_rx = typecast(rest(rlen + 1:rlen + 2), 'uint16');
            if pil_link.crc16([hdr, reply]) ~= crc_rx
                obj.resync();
                error('pil_link:crc', 'Reply CRC mismatch (command 0x%02X).', cmd);
            end

            if rcmd == pil_link.RSP_ERROR
                if rlen ~= 2
                    error('pil_link:protocol', 'Error reply of %d bytes, expected 2.', rlen);
                end
                code = double(reply(2));
                if code >= 1 && code <= numel(pil_link.ERROR_NAMES)
                    name = pil_link.ERROR_NAMES{code};
                else
                    name = 'UNKNOWN';
                end
                error('pil_link:board', 'Board rejected command 0x%02X with error %d (%s).', double(reply(1)), code, name);
            end
            if rcmd ~= bitor(uint8(cmd), uint8(128))
                obj.resync();
                error('pil_link:protocol', 'Reply command 0x%02X does not answer request 0x%02X.', rcmd, cmd);
            end
        end

        function text = info(obj)
            %INFO Firmware identification text (variant, flags, git, compiler, clock, flash).
            text = char(obj.request(1, uint8([])));
        end

        function v = ocv(obj, soc)
            %OCV Open-circuit voltage of one cell at the state of charge SOC.
            v = typecast(obj.request(16, typecast(single(soc), 'uint8')), 'single');
        end

        function lambda = lut(obj, q)
            %LUT Co-state from the look-up table; q = [SoC_bat SoC_SC T f], already clamped.
            lambda = obj.costate(17, q);
        end

        function lambda = nn(obj, q)
            %NN Co-state from the network; q = [SoC_bat SoC_SC T f], already clamped.
            lambda = obj.costate(18, q);
        end

        function r = step(obj, in, src, want_h)
            %STEP One controller decision.
            %   R = STEP(IN, SRC, WANT_H): IN = [soc_bat soc_sc temp_c t_env_c p_req_w f_kw],
            %   SRC 0 = table, 1 = network. With WANT_H the board also returns the
            %   Hamiltonian of the 101 candidates (from a second, untimed call).
            if nargin < 4, want_h = false; end
            in = reshape(single(in), 1, []);
            if numel(in) ~= 6
                error('pil_link:argument', 'step needs 6 input values, got %d.', numel(in));
            end
            payload = [uint8(src), uint8(want_h ~= 0), uint8([0 0]), typecast(in, 'uint8')];
            reply = obj.request(32, payload);
            n_expect = 20 + 404 * (want_h ~= 0);
            if numel(reply) ~= n_expect
                error('pil_link:protocol', 'STEP reply of %d bytes, expected %d.', numel(reply), n_expect);
            end
            ints = typecast(reply(1:8), 'int32');
            fl = typecast(reply(9:16), 'single');
            r.idx = ints(1);
            r.fallback = ints(2);
            r.lambda = fl(1);
            r.p_bat_w = fl(2);
            r.cycles = typecast(reply(17:20), 'uint32');
            if want_h
                r.h = typecast(reply(21:424), 'single');
            else
                r.h = [];
            end
        end
    end

    methods (Access = private)
        function lambda = costate(obj, cmd, q)
            q = reshape(single(q), 1, []);
            if numel(q) ~= 4
                error('pil_link:argument', 'The query needs 4 values, got %d.', numel(q));
            end
            lambda = typecast(obj.request(cmd, typecast(q, 'uint8')), 'single');
        end

        function bytes = read_bytes(obj, n)
            % Read exactly n bytes or fail. On a timeout serialport returns fewer bytes
            % (with a warning) or raises an error; both end up as pil_link:timeout.
            % read() returns doubles whatever the data type, so convert back to bytes.
            try
                bytes = uint8(read(obj.sp, n, 'uint8'));
            catch err
                obj.resync();
                error('pil_link:timeout', 'Serial read of %d bytes failed: %s', n, err.message);
            end
            if numel(bytes) ~= n
                obj.resync();
                error('pil_link:timeout', 'Timeout: got %d of %d bytes from the board.', numel(bytes), n);
            end
        end

        function resync(obj)
            % Drop whatever is still in flight so the next request starts clean.
            pause(0.06);      % the board gives up on an incomplete frame after 50 ms
            flush(obj.sp, 'input');
        end
    end

    methods (Static)
        function crc = crc16(bytes, crc)
            %CRC16 CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) of a byte vector (uint16).
            %   CRC16(BYTES, SEED) continues from the checksum SEED instead of 0xFFFF.
            if nargin < 2
                c = 65535;
            else
                c = double(crc);
            end
            tbl = pil_link.CRC_TABLE;
            b = double(bytes(:)).';
            for k = 1:numel(b)
                c = bitxor(bitand(bitshift(c, 8), 65535), tbl(bitxor(bitshift(c, -8), b(k)) + 1));
            end
            crc = uint16(c);
        end

        function selfcheck()
            %SELFCHECK Error unless the CRC reproduces the catalogue check value 0x29B1.
            if pil_link.crc16(uint8('123456789')) ~= uint16(hex2dec('29B1'))
                error('pil_link:crc', 'CRC-16/CCITT-FALSE check value of "123456789" is wrong.');
            end
        end
    end

    methods (Static, Access = private)
        function t = make_crc_table()
            t = zeros(1, 256);
            for i = 0:255
                c = i * 256;
                for k = 1:8
                    if bitand(c, 32768)
                        c = bitxor(bitand(c * 2, 65535), 4129);   % 0x1021
                    else
                        c = bitand(c * 2, 65535);
                    end
                end
                t(i + 1) = c;
            end
        end
    end
end

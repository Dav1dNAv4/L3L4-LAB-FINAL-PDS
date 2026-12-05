function data = mp3_strip_id3(data)
% MP3_STRIP_ID3  Quita una etiqueta ID3v2 inicial (10 bytes + tamano syncsafe) si el archivo la trae.
data = uint8(data(:).');
if numel(data) > 10 && all(data(1:3) == uint8('ID3'))
    sz = double(data(7))*2^21 + double(data(8))*2^14 + double(data(9))*2^7 + double(data(10));
    data = data(11+sz:end);
end
end

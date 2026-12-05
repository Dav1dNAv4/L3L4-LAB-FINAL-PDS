function crc = crc16_mp3(bits)
% CRC16_MP3  CRC-16 de la norma (polinomio x^16+x^15+x^2+1 = 0x8005, registro inicial 0xFFFF), bit a bit.
%   bits: fila de 0/1 con los bits protegidos (los 16 ultimos bits de la cabecera y la informacion lateral).
crc = 65535;
for k = 1:numel(bits)
    fb = bitxor(bitshift(crc, -15), double(bits(k)));
    crc = bitand(bitshift(crc, 1), 65535);
    if fb, crc = bitxor(crc, 32773); end      % 0x8005
end
end

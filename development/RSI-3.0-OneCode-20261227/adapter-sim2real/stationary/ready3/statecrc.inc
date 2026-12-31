// Unitree LowState CRC. Word order is the SDK IDL layout, most significant bit first.
static std::uint32_t crc32(const std::uint32_t* data,std::size_t words) {
    std::uint32_t crc=0xffffffffU;
    for(std::size_t i=0;i<words;++i){
        crc^=data[i];
        for(int bit=0;bit<32;++bit)
            crc=(crc<<1) ^ ((crc>>31) ? 0x04c11db7U : 0U);
    }
    return crc;
}

#include "so_file.h"

#include <elf.h>

#include <cstring>

namespace {

int value(char c) {
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    return c == '+' ? 62 : c == '/' ? 63 : -1;
}

bool decode(const std::string& in, std::string& out) {
    if (in.empty() || in.size() % 4 != 0) return false;
    const size_t pad = in[in.size() - 1] != '=' ? 0 : in[in.size() - 2] != '=' ? 1 : 2;
    out.clear();
    out.reserve(in.size() / 4 * 3);
    unsigned bits = 0;
    for (size_t i = 0; i < in.size(); ++i) {
        const int v = i >= in.size() - pad ? 0 : value(in[i]);
        if (v < 0) return false;
        bits = bits << 6 | unsigned(v);
        if (i % 4 == 3) {
            out += char(bits >> 16);
            out += char(bits >> 8);
            out += char(bits);
            bits = 0;
        }
    }
    out.resize(out.size() - pad);
    return true;
}

}  // namespace

std::string decode_so(const std::string& base64, std::string& bytes) {
    if (base64.size() > (kMaxSoSize + 2) / 3 * 4) return "so 가 4 MB 를 넘음";
    if (!decode(base64, bytes)) return "so 가 base64 형식이 아님";
    if (bytes.size() > kMaxSoSize) return "so 가 4 MB 를 넘음";

    Elf64_Ehdr h;
    if (bytes.size() < sizeof h) return "so 가 ELF 파일이 아님";
    std::memcpy(&h, bytes.data(), sizeof h);
    if (std::memcmp(h.e_ident, ELFMAG, SELFMAG) != 0) return "so 가 ELF 파일이 아님";
    if (h.e_ident[EI_CLASS] != ELFCLASS64 || h.e_ident[EI_DATA] != ELFDATA2LSB || h.e_machine != EM_X86_64)
        return "so 가 x86-64 용이 아님";
    if (h.e_type != ET_DYN) return "so 가 공유 라이브러리가 아님";
    // 잘린 파일은 실행 도중에 죽으므로 여기서 거른다
    if (h.e_phentsize != sizeof(Elf64_Phdr) || h.e_phnum == 0 || h.e_phoff > bytes.size() ||
        h.e_phnum * sizeof(Elf64_Phdr) > bytes.size() - h.e_phoff)
        return "so 파일이 잘렸거나 깨짐";
    for (int i = 0; i < h.e_phnum; ++i) {
        Elf64_Phdr p;
        std::memcpy(&p, bytes.data() + h.e_phoff + i * sizeof p, sizeof p);
        if (p.p_offset > bytes.size() || p.p_filesz > bytes.size() - p.p_offset) return "so 파일이 잘렸거나 깨짐";
    }
    return "";
}

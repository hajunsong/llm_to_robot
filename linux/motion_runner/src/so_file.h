// /motion/request 로 받은 so (base64) 를 풀고 형식을 확인한다. 내용이 안전한지는 확인하지 못한다.
#pragma once
#include <string>

constexpr size_t kMaxSoSize = 4u << 20;  // [byte]

std::string decode_so(const std::string& base64, std::string& bytes);  // 쓸 수 있으면 "", 아니면 이유

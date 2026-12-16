#include "source_check.h"

#include <cctype>
#include <regex>
#include <sstream>

std::string check_source(const std::string& src) {
    if (src.size() > 64 * 1024) return "코드가 64KB 보다 큼";
    if (src.find('\0') != std::string::npos) return "코드에 널 문자가 있음";

    // 주석을 공백으로, 문자열 내용을 빈 문자열로 바꾼 사본을 만든다
    std::string out;
    for (size_t i = 0; i < src.size();) {
        const char c = src[i];
        if (c == '\\' && i + 1 < src.size() && (src[i + 1] == '\n' || src[i + 1] == '\r'))
            return "줄 끝의 \\ 는 쓸 수 없음";
        if (c == '/' && i + 1 < src.size() && src[i + 1] == '/') {
            while (i < src.size() && src[i] != '\n') {
                if (src[i] == '\\' && i + 1 < src.size() && (src[i + 1] == '\n' || src[i + 1] == '\r'))
                    return "줄 끝의 \\ 는 쓸 수 없음";
                ++i;
            }
        } else if (c == '/' && i + 1 < src.size() && src[i + 1] == '*') {
            const size_t end = src.find("*/", i + 2);
            if (end == std::string::npos) return "주석이 닫히지 않음";
            out += ' ';
            i = end + 2;
        } else if (c == '"' || c == '\'') {
            if (c == '"' && !out.empty() && out.back() == 'R') return "raw 문자열은 쓸 수 없음";
            const size_t start = i++;
            while (i < src.size() && src[i] != c && src[i] != '\n') i += src[i] == '\\' ? 2 : 1;
            if (i >= src.size() || src[i] != c) return "문자열이 닫히지 않음";
            ++i;
            const std::string text = src.substr(start, i - start);
            out += text == "\"motion.h\"" ? text : std::string(2, c);
        } else {
            out += c;
            ++i;
        }
    }

    static const std::regex include(R"re(\s*#\s*include\s*"motion\.h"\s*)re");
    std::istringstream lines(out);
    for (std::string line; std::getline(lines, line);)
        if ((line.find('#') != std::string::npos || line.find("%:") != std::string::npos) &&
            !std::regex_match(line, include))
            return "전처리 지시문은 #include \"motion.h\" 만 쓸 수 있음";

    static const std::regex banned(R"(\b(asm|__\w*)\b)");
    std::smatch m;
    if (std::regex_search(out, m, banned)) return "쓸 수 없는 이름: " + m.str();
    return "";
}

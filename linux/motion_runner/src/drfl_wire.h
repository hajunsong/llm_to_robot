// DRFL 호출 하나를 자식과 실행기 사이에 실어 나르는 묶음. 소켓 메시지 하나에 호출 하나.
//   요청: Op::Drfl (int32), 함수 번호 (int32), 인자
//   답:   상태 1바이트 (kDrflOk 등), 반환값, 다시 복사할 배열
#pragma once
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

constexpr size_t kDrflMaxMessage = 60000;  // [byte]
constexpr char kDrflDenied = 0, kDrflOk = 1, kDrflFailed = 2;

struct DrflBuf {
    std::vector<char> b;
    size_t pos = 0;
    void put(const void* p, size_t n) { b.insert(b.end(), static_cast<const char*>(p), static_cast<const char*>(p) + n); }
    // 포인터가 비었는지도 함께 보낸다
    void putp(const void* p, size_t n) {
        const char has = p != nullptr;
        put(&has, 1);
        if (has) put(p, n);
    }
    void puts(const char* s) {
        const char has = s != nullptr;
        put(&has, 1);
        if (!has) return;
        const uint32_t n = std::strlen(s);
        put(&n, 4);
        put(s, n);
    }
    bool get(void* p, size_t n) {
        if (pos + n > b.size()) {
            std::memset(p, 0, n);
            pos = b.size();
            return false;
        }
        std::memcpy(p, b.data() + pos, n);
        pos += n;
        return true;
    }
    bool getp(void* p, size_t n) {
        char has = 0;
        get(&has, 1);
        if (!has) return false;
        if (p) return get(p, n);
        pos += n;  // 받는 쪽이 버리는 값
        return false;
    }
    bool gets(std::string& s) {
        char has = 0;
        uint32_t n = 0;
        get(&has, 1);
        if (!has || !get(&n, 4) || pos + n > b.size()) return false;
        s.assign(b.data() + pos, n);
        pos += n;
        return true;
    }
};

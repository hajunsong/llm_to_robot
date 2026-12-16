// 표준 입력의 코드를 검사해 이유를 출력한다 (시험용)
#include <iostream>
#include <iterator>

#include "source_check.h"

int main() {
    const std::string src{std::istreambuf_iterator<char>(std::cin), {}};
    std::cout << check_source(src);
}

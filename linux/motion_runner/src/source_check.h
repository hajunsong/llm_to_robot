// 네트워크로 받은 동작 코드를 컴파일하기 전의 검사. 모델PC 의 검사기를 거치지 않은 코드도 올 수 있다.
// 컴파일러가 이 PC 의 파일을 읽게 만드는 길(#include, .incbin)을 막는 것이 목적이고,
// 실행 중의 접근은 자식 프로세스의 sandbox.h 가 막는다.
#pragma once
#include <string>

// 괜찮으면 빈 문자열, 아니면 이유
std::string check_source(const std::string& source);

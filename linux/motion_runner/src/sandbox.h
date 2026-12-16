// 자식 프로세스가 할 수 있는 일을 줄인다. so 를 읽기 전에 부른다.
// 파일은 /usr 과 so 만 읽을 수 있고, 네트워크와 새 프로세스, 다른 프로세스에 신호 보내기는 막힌다.
#pragma once

bool enter_sandbox(const char* so_path);  // 실패하면 false. 그때는 so 를 실행하지 않는다

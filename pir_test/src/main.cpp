#include <Arduino.h>
#include "programs.h"

// 当前总控只运行阶段A。test.cpp保留备用，但不参与当前构建和执行。

void setup()
{
  stage_a_program::setup();
}

void loop()
{
  stage_a_program::loop();
}

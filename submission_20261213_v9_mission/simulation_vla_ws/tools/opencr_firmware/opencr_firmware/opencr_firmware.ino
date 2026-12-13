#include <TurtleBot3_ROS2.h>

void setup()
{
  TurtleBot3Core::begin("Waffle_OpenManipulator");
}

void loop()
{
  TurtleBot3Core::run();
}
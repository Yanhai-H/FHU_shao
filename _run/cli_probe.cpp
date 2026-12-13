#include <opencv2/opencv.hpp>
#include <cstdio>
const std::string keys =
  "{help h usage ? | | help}"
  "{@config-path | configs/sentry.yaml | cfg}"
  "{img-port | 9874 | img}"
  "{ann-port | 9875 | ann}"
  "{nav-port | 9877 | nav}";
int main(int argc, char ** argv)
{
  cv::CommandLineParser cli(argc, argv, keys);
  printf("img=%d ann=%d nav=%d\n", cli.get<int>("img-port"), cli.get<int>("ann-port"),
         cli.get<int>("nav-port"));
  return 0;
}

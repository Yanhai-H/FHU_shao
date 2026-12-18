#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <Eigen/Dense>  // 必须在opencv2/core/eigen.hpp上面
#include <algorithm>
#include <cmath>
#include <fstream>
#include <opencv2/core/eigen.hpp>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "tools/img_tools.hpp"
#include "tools/math_tools.hpp"

const std::string keys =
  "{help h usage ? |                          | 输出命令行参数说明}"
  "{config-path c  | configs/calibration.yaml | yaml配置文件路径 }"
  "{@input-folder  | assets/img_with_q        | 输入文件夹路径   }"
  "{no-show        | false                    | 不弹窗逐张显示（批量/无图形环境）}";

constexpr double kDefaultMaxReprojPx = 5.0;

std::vector<cv::Point3f> centers_3d(const cv::Size & pattern_size, const float center_distance)
{
  std::vector<cv::Point3f> centers_3d;

  for (int i = 0; i < pattern_size.height; i++) {
    for (int j = 0; j < pattern_size.width; j++) {
      float x = 0;
      float y = (-j + 0.5 * pattern_size.width) * center_distance;
      float z = (-i + 0.5 * pattern_size.height) * center_distance;
      centers_3d.push_back({x, y, z});
    }
  }

  return centers_3d;
}

bool read_q(const std::string & q_path, Eigen::Quaterniond & q)
{
  std::ifstream q_file(q_path);
  double w, x, y, z;
  if (!(q_file >> w >> x >> y >> z)) return false;
  q = Eigen::Quaterniond(w, x, y, z);
  if (!(q.norm() > 1e-6) || !q.coeffs().allFinite()) return false;
  q.normalize();
  return true;
}

/// 找圆点板：先原图，失败再用 CLAHE 增强 / 自适应阈值兜底（暗图、低对比度很常见）
bool find_circles(
  const cv::Mat & img, const cv::Size & pattern_size, std::vector<cv::Point2f> & centers)
{
  if (cv::findCirclesGrid(img, pattern_size, centers)) return true;

  cv::Mat gray;
  if (img.channels() == 3)
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
  else
    gray = img;

  cv::Mat enhanced;
  cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(2.0, cv::Size(8, 8));
  clahe->apply(gray, enhanced);
  if (cv::findCirclesGrid(enhanced, pattern_size, centers)) return true;

  cv::Mat bin;
  cv::adaptiveThreshold(
    enhanced, bin, 255, cv::ADAPTIVE_THRESH_GAUSSIAN_C, cv::THRESH_BINARY, 101, 5);
  return cv::findCirclesGrid(bin, pattern_size, centers);
}

double mean_reproj_error(
  const std::vector<cv::Point3f> & obj, const std::vector<cv::Point2f> & img_pts,
  const cv::Matx33d & camera_matrix, const cv::Mat & distort_coeffs, const cv::Mat & rvec,
  const cv::Mat & tvec)
{
  std::vector<cv::Point2f> proj;
  cv::projectPoints(obj, rvec, tvec, camera_matrix, distort_coeffs, proj);
  if (proj.empty()) return 1e9;
  double sum = 0.0;
  for (size_t i = 0; i < proj.size(); i++) sum += cv::norm(proj[i] - img_pts[i]);
  return sum / proj.size();
}

struct LoadStats
{
  int total = 0;
  int ok = 0;
  int bad_detect = 0;
  int bad_reproj = 0;
  int bad_q = 0;
};

void load(
  const std::string & input_folder, const std::string & config_path,
  std::vector<double> & R_gimbal2imubody_data, std::vector<cv::Mat> & R_world2gimbal_list,
  std::vector<cv::Mat> & t_world2gimbal_list, std::vector<cv::Mat> & rvecs,
  std::vector<cv::Mat> & tvecs, double & max_reproj_px, LoadStats & stats, bool show)
{
  // 读取yaml参数
  auto yaml = YAML::LoadFile(config_path);
  auto pattern_cols = yaml["pattern_cols"].as<int>();
  auto pattern_rows = yaml["pattern_rows"].as<int>();
  auto center_distance_mm = yaml["center_distance_mm"].as<double>();
  R_gimbal2imubody_data = yaml["R_gimbal2imubody"].as<std::vector<double>>();
  auto camera_matrix_data = yaml["camera_matrix"].as<std::vector<double>>();
  auto distort_coeffs_data = yaml["distort_coeffs"].as<std::vector<double>>();
  max_reproj_px = kDefaultMaxReprojPx;
  if (yaml["max_reproj_px"]) max_reproj_px = yaml["max_reproj_px"].as<double>();

  cv::Size pattern_size(pattern_cols, pattern_rows);
  Eigen::Matrix<double, 3, 3, Eigen::RowMajor> R_gimbal2imubody(R_gimbal2imubody_data.data());
  cv::Matx33d camera_matrix(camera_matrix_data.data());
  cv::Mat distort_coeffs(distort_coeffs_data);
  auto centers_3d_ = centers_3d(pattern_size, center_distance_mm);

  bool warned_intrinsics = false;

  for (int i = 1; true; i++) {
    // 读取图片和对应四元数
    auto img_path = fmt::format("{}/{}.jpg", input_folder, i);
    auto q_path = fmt::format("{}/{}.txt", input_folder, i);
    auto img = cv::imread(img_path);
    if (img.empty()) break;
    stats.total++;

    if (!warned_intrinsics) {
      warned_intrinsics = true;
      double dx = camera_matrix(0, 2) - img.cols / 2.0;
      double dy = camera_matrix(1, 2) - img.rows / 2.0;
      if (std::abs(dx) > 0.1 * img.cols || std::abs(dy) > 0.1 * img.rows) {
        fmt::print(
          "[警告] 内参主点 cx={:.1f} cy={:.1f} 与图像 {}x{} 中心 ({:.1f},{:.1f}) 偏差 "
          "({:+.0f},{:+.0f}) px\n"
          "       内参可能不是这台相机/当前分辨率的 → 先用功能9重标内参，否则结果会偏\n",
          camera_matrix(0, 2), camera_matrix(1, 2), img.cols, img.rows, img.cols / 2.0,
          img.rows / 2.0, dx, dy);
      }
    }

    Eigen::Quaterniond q;
    if (!read_q(q_path, q)) {
      stats.bad_q++;
      fmt::print("[failure] {} (四元数 txt 缺失或无效)\n", img_path);
      continue;
    }

    // 计算云台的欧拉角
    Eigen::Matrix3d R_imubody2imuabs = q.toRotationMatrix();
    Eigen::Matrix3d R_gimbal2world =
      R_gimbal2imubody.transpose() * R_imubody2imuabs * R_gimbal2imubody;
    Eigen::Vector3d ypr = tools::eulers(R_gimbal2world, 2, 1, 0) * 57.3;  // degree

    // 在图片上显示云台的欧拉角，用来检验R_gimbal2imubody是否正确
    auto drawing = img.clone();
    tools::draw_text(drawing, fmt::format("yaw   {:.2f}", ypr[0]), {40, 40}, {0, 0, 255});
    tools::draw_text(drawing, fmt::format("pitch {:.2f}", ypr[1]), {40, 80}, {0, 0, 255});
    tools::draw_text(drawing, fmt::format("roll  {:.2f}", ypr[2]), {40, 120}, {0, 0, 255});

    // 识别标定板（暗图自动 CLAHE 兜底）
    std::vector<cv::Point2f> centers_2d;
    auto success = find_circles(img, pattern_size, centers_2d);

    // 显示识别结果（--no-show 时跳过，批量/无图形环境用）
    if (show) {
      cv::drawChessboardCorners(drawing, pattern_size, centers_2d, success);
      cv::resize(drawing, drawing, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
      cv::imshow("Press any to continue", drawing);
      cv::waitKey(0);
    }

    if (!success) {
      stats.bad_detect++;
      fmt::print("[failure] {} (未识别到圆点板)\n", img_path);
      continue;
    }

    // 计算所需的数据：IPPE 初值 + LM 精修 + 重投影误差过滤
    Eigen::Matrix3d R_world2gimbal = R_gimbal2world.transpose();
    cv::Mat t_world2gimbal = (cv::Mat_<double>(3, 1) << 0, 0, 0);
    cv::Mat R_world2gimbal_cv;
    cv::eigen2cv(R_world2gimbal, R_world2gimbal_cv);
    cv::Mat rvec, tvec;
    cv::solvePnP(
      centers_3d_, centers_2d, camera_matrix, distort_coeffs, rvec, tvec, false, cv::SOLVEPNP_IPPE);
    try {
      cv::solvePnPRefineLM(centers_3d_, centers_2d, camera_matrix, distort_coeffs, rvec, tvec);
    } catch (const cv::Exception &) {
    }
    double reproj = mean_reproj_error(
      centers_3d_, centers_2d, camera_matrix, distort_coeffs, rvec, tvec);
    if (reproj > max_reproj_px) {
      stats.bad_reproj++;
      fmt::print(
        "[failure] {} (重投影 {:.2f}px > {:.2f}px，内参/板子参数可能不对)\n", img_path, reproj,
        max_reproj_px);
      continue;
    }

    // 记录所需的数据
    stats.ok++;
    fmt::print("[success] {}  (重投影 {:.2f}px)\n", img_path, reproj);
    R_world2gimbal_list.emplace_back(R_world2gimbal_cv);
    t_world2gimbal_list.emplace_back(t_world2gimbal);
    rvecs.emplace_back(rvec);
    tvecs.emplace_back(tvec);
  }
}

void print_yaml(
  const std::vector<double> & R_gimbal2imubody_data, const cv::Mat & R_camera2gimbal,
  const cv::Mat & t_camera2gimbal, const Eigen::Vector3d & camera_ypr, double distance,
  const Eigen::Vector3d & board_ypr)
{
  YAML::Emitter result;
  std::vector<double> R_camera2gimbal_data(
    R_camera2gimbal.begin<double>(), R_camera2gimbal.end<double>());
  std::vector<double> t_camera2gimbal_data(
    t_camera2gimbal.begin<double>(), t_camera2gimbal.end<double>());

  result << YAML::BeginMap;
  result << YAML::Key << "R_gimbal2imubody";
  result << YAML::Value << YAML::Flow << R_gimbal2imubody_data;
  result << YAML::Newline;
  result << YAML::Newline;
  result << YAML::Comment(fmt::format(
    "相机同理想情况的偏角: yaw{:.2f} pitch{:.2f} roll{:.2f} degree", camera_ypr[0], camera_ypr[1],
    camera_ypr[2]));
  result << YAML::Newline;
  result << YAML::Comment(fmt::format("标定板到世界坐标系原点的水平距离: {:.2f} m", distance));
  result << YAML::Newline;
  result << YAML::Comment(fmt::format(
    "标定板同竖直摆放时的偏角: yaw{:.2f} pitch{:.2f} roll{:.2f} degree", board_ypr[0], board_ypr[1],
    board_ypr[2]));
  result << YAML::Key << "R_camera2gimbal";
  result << YAML::Value << YAML::Flow << R_camera2gimbal_data;
  result << YAML::Key << "t_camera2gimbal";
  result << YAML::Value << YAML::Flow << t_camera2gimbal_data;
  result << YAML::Newline;
  result << YAML::EndMap;

  fmt::print("\n{}\n", result.c_str());
}

int main(int argc, char * argv[])
{
  // 读取命令行参数
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto input_folder = cli.get<std::string>(0);
  auto config_path = cli.get<std::string>("config-path");

  // 从输入文件夹中加载标定所需的数据
  std::vector<double> R_gimbal2imubody_data;
  std::vector<cv::Mat> R_world2gimbal_list, t_world2gimbal_list;
  std::vector<cv::Mat> rvecs, tvecs;
  double max_reproj_px = kDefaultMaxReprojPx;
  LoadStats stats;
  load(
    input_folder, config_path, R_gimbal2imubody_data, R_world2gimbal_list, t_world2gimbal_list,
    rvecs, tvecs, max_reproj_px, stats, !cli.has("no-show"));

  fmt::print(
    "\n[汇总] 共 {} 帧：有效 {}，未识别 {}，重投影超限 {}，四元数缺失 {}\n", stats.total, stats.ok,
    stats.bad_detect, stats.bad_reproj, stats.bad_q);
  if (stats.ok < 3) {
    fmt::print("[错误] 有效帧不足 3 帧（手眼标定至少 3 帧，建议 10~20 帧不同姿态）\n");
    return 2;
  }
  if (stats.ok < 6) {
    fmt::print("[警告] 有效帧只有 {} 帧，偏少（建议 10~20 帧、姿态变化尽量大）\n", stats.ok);
  }

  // 手眼标定
  cv::Mat R_gimbal2camera, t_gimbal2camera;
  cv::Mat R_world2board, t_world2board;
  try {
    cv::calibrateRobotWorldHandEye(
      rvecs, tvecs, R_world2gimbal_list, t_world2gimbal_list, R_world2board, t_world2board,
      R_gimbal2camera, t_gimbal2camera);
  } catch (const cv::Exception & e) {
    fmt::print("[错误] calibrateRobotWorldHandEye 失败：{}\n", e.err);
    return 2;
  }
  t_gimbal2camera /= 1e3;  // mm to m
  t_world2board /= 1e3;    // mm to m

  // 计算所需的数据
  cv::Mat R_camera2gimbal, t_camera2gimbal;
  cv::Mat R_board2world, t_board2world;
  cv::transpose(R_gimbal2camera, R_camera2gimbal);
  cv::transpose(R_world2board, R_board2world);
  t_camera2gimbal = -R_camera2gimbal * t_gimbal2camera;
  t_board2world = -R_board2world * t_world2board;

  // 计算相机同理想情况的偏角
  Eigen::Matrix3d R_camera2gimbal_eigen;
  cv::cv2eigen(R_camera2gimbal, R_camera2gimbal_eigen);
  Eigen::Matrix3d R_gimbal2ideal{{0, -1, 0}, {0, 0, -1}, {1, 0, 0}};
  Eigen::Matrix3d R_camera2ideal = R_gimbal2ideal * R_camera2gimbal_eigen;
  Eigen::Vector3d camera_ypr = tools::eulers(R_camera2ideal, 1, 0, 2) * 57.3;  // degree

  // 计算标定板到世界坐标系原点的水平距离
  auto x = t_board2world.at<double>(0);
  auto y = t_board2world.at<double>(1);
  auto distance = std::sqrt(x * x + y * y);

  // 计算标定板同竖直摆放时的偏角
  Eigen::Matrix3d R_board2world_eigen;
  cv::cv2eigen(R_board2world, R_board2world_eigen);
  Eigen::Vector3d board_ypr = tools::eulers(R_board2world_eigen, 2, 1, 0) * 57.3;  // degree

  // 输出yaml
  print_yaml(
    R_gimbal2imubody_data, R_camera2gimbal, t_camera2gimbal, camera_ypr, distance, board_ypr);
  return 0;
}

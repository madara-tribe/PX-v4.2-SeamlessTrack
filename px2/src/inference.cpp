#include "inference.h"

#define ONNX_YOLO_PATH "/weights/yolov7Tiny_640_640.onnx"
#define YOLO_INPUT_H 640
#define YOLO_INPUT_W 640
#define IMG_WIDTH 1920
#define IMG_HEIGHT 1080
#define ARK_TIME 300
#define Y_INTERVAL 5

using namespace std::chrono_literals;
static sort::SortTracker g_sorter;
constexpr int AGE_GATE = 5; // allow up to 5 frames without detection

namespace onnx_inference
{
OnnxInferenceNode::OnnxInferenceNode()
: Node("px2")
{
  // ----- Params -----
  this->declare_parameter<std::string>("device_path", "/dev/video2");
  this->declare_parameter<int>("lost_max_frames", 15);
  this->declare_parameter<bool>("save_frames", false);
  this->declare_parameter<bool>("enforce_bgr8", true);
  this->declare_parameter<std::string>("thirds_target_", "center");
  this->declare_parameter<bool>("preprocess_enable", true);
  this->declare_parameter<double>("hfov", 70.4);
  this->declare_parameter<double>("vfov", 43.3);
  this->declare_parameter<double>("Xcenter_deg2", 90.0);
  this->declare_parameter<double>("Ycenter_deg2", 60.0);

  device_path       = this->get_parameter("device_path").as_string();
  lost_max_frames_  = this->get_parameter("lost_max_frames").as_int();
  save_frames_      = this->get_parameter("save_frames").as_bool();
  enforce_bgr8_     = this->get_parameter("enforce_bgr8").as_bool();
  thirds_target_     = parseThirdsTarget(this->get_parameter("thirds_target_").as_string());
  preproc_enable_ = this->get_parameter("preprocess_enable").as_bool();  
  hfov_deg = this->get_parameter("hfov").as_double();  
  vfov_deg = this->get_parameter("vfov").as_double();  
  Xcenter_deg = this->get_parameter("Xcenter_deg2").as_double();  
  Ycenter_deg = this->get_parameter("Ycenter_deg2").as_double();  
  
  // ----- Publisher for servo setpoints -----
  rclcpp::QoS qos(10);
  qos.reliable().durability_volatile(); // stream; don"t latch servo commands
  pub_abs_ = this->create_publisher<custom_msgs::msg::AbsResult>("inference", qos);
  
  // Create a reentrant group so ACK callback can run while we wait
  ack_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  rclcpp::SubscriptionOptions opts;
  opts.callback_group = ack_group_;
  
  px3_ack_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "px3_ack", rclcpp::QoS(10),
      [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        if (!m->data) return;
        {
          std::lock_guard<std::mutex> lk(ack_mtx_);
          ack_ready_ = true;
        }
        ack_cv_.notify_one();
      },
      opts);

  // ----- px3_ready (latched) -----
  rclcpp::QoS ready_qos(1);
  ready_qos.reliable().transient_local();  // receive latched True
  px3_ready_sub_ = this->create_subscription<std_msgs::msg::Bool>(
    "px3_ready", ready_qos,
    [this](const std_msgs::msg::Bool::SharedPtr msg){
      if (msg->data) {
        px3_ready_ = true;
        RCLCPP_INFO(this->get_logger(), "px2: received px3_ready=True");
      }
    });
  
  // ----- Open camera -----
  RCLCPP_INFO(this->get_logger(), "Opening camera at: %s", device_path.c_str());
  cap_.open(device_path); // optionally: cap_.open(device_path, cv::CAP_V4L2);
  if (!cap_.isOpened()) {
    RCLCPP_ERROR(this->get_logger(), "Failed to open camera device: %s", device_path.c_str());
    rclcpp::shutdown();
    return;
  }
  cap_.set(cv::CAP_PROP_FPS, 30);
  cap_.set(cv::CAP_PROP_FRAME_WIDTH, IMG_WIDTH);
  cap_.set(cv::CAP_PROP_FRAME_HEIGHT, IMG_HEIGHT);

  // ---- Load YOLO once ----
  yolo_ = std::make_unique<YoloDetect>(pkg_path + std::string(ONNX_YOLO_PATH));

  // Run the pipeline once when allowed
  timer_ = this->create_wall_timer(50ms, std::bind(&OnnxInferenceNode::callbackInference, this));
}

// Block until ACK or timeout
bool OnnxInferenceNode::wait_for_ack_ms(int timeout_ms)
{
  std::unique_lock<std::mutex> lk(ack_mtx_);
  ack_ready_ = false;
  return ack_cv_.wait_for(
      lk, std::chrono::milliseconds(timeout_ms),
      [this]{ return ack_ready_; });
}

void OnnxInferenceNode::saveThirdsOverlayIfNeeded(const cv::Mat& frame,
                                                  const cv::Rect2d& roi_img,
                                                  int frame_id,
                                                  const std::string& name_prefix)
{
  if (!this->save_frames_) return;
  cv::Mat vis = frame.clone();
  //   X: (target_x, H/2), color red
  //   Y: (W/2, target_y), color magenta
  drawThirdsOverlayXY(vis,
                      (target_x >= 0 ? static_cast<int>(std::lround(target_x)) : -1),
                      (target_y >= 0 ? static_cast<int>(std::lround(target_y)) : -1),
                      /*grid*/ {0,255,255}, /*x_color*/ {0,0,255}, /*y_color*/ {255,0,255});
  cv::rectangle(vis, roi_img, {0,255,0}, 2);
  const std::string out = this->pkg_path + "data/" + name_prefix
                        + std::to_string(frame_id) + ".png";
  std::cout << "image saved!: " << out << std::endl;
  cv::imwrite(out, vis);
}

void OnnxInferenceNode::callbackInference()
{
  if (started_ || !px3_ready_) return;
  started_ = true;
  
  RCLCPP_INFO(this->get_logger(), "[px2] Starting DETECT→TRACK pipeline.");
  int frame_id = 0;
  cv::Mat frame;
  
  while (rclcpp::ok() && cap_.read(frame)) {
    if (frame.empty()) continue;
    const cv::Size imsz = frame.size();

    if (preproc_enable_) {
      applyGlobalPreproc(frame, gamma_all, clahe_all, sharp_all, frame);
    }
    cv::Mat inputImage = yolo_->preprocess(frame, YOLO_INPUT_H, YOLO_INPUT_W);
    std::vector<Ort::Value> outputTensors = yolo_->RunInference(inputImage);
    std::vector<Result> results = yolo_->postprocess(imsz, outputTensors);

    std::vector<sort::Detection> dets;
    dets.reserve(results.size());
    for (const auto& r : results) {
      cv::Rect2f b((float)std::min(r.x1, r.x2),
                  (float)std::min(r.y1, r.y2),
                  (float)std::max(1, std::abs(r.x2 - r.x1)),
                  (float)std::max(1, std::abs(r.y2 - r.y1)));
      dets.push_back(sort::Detection{b, r.accuracy, r.obj_id});
    }
    auto tracks = g_sorter.update(dets);

    (void)tracks; // currently not used for downstream logic here
    std::optional<Result> picked;
    int best_area = -1;
    for (const auto& r : results) {
      int w = std::abs(r.x2 - r.x1);
      int h = std::abs(r.y2 - r.y1);
      int area = w * h;
      if (area > best_area) { best_area = area; picked = r; }
    }
    
    if (picked){
      // bbox sanity
      cv::Rect2d box(
        std::min(picked->x1, picked->x2),
        std::min(picked->y1, picked->y2),
        std::max(1, std::abs(picked->x2 - picked->x1)),
        std::max(1, std::abs(picked->y2 - picked->y1))
      );
      if (box.area() <= 1.f) { ++frame_id; continue; }
      
      // x angle
      const double cx = box.x + 0.5 * box.width;
      target_x = thirdsX(IMG_WIDTH, thirds_target_, cx);
      const double e_px = target_x - cx;
      const double yaw_deg = pixelDxToYawDeg(e_px, (double)IMG_WIDTH, hfov_deg);
      double X_servo = Xcenter_deg + yaw_deg;
      servo_x_deg_ = std::clamp(X_servo, 0.0, 180.0);
      Yaw_publishState(static_cast<float>(servo_x_deg_));
      //RCLCPP_INFO(this->get_logger(),
      //"x is [thirds] W=%d | bbox_cx=%.1f -> target_x=%.1f | e_px=%.1f | yaw=%.2f° | servo_x_deg_=%.2f°, Xcenter_deg|=%.2f°",
      //IMG_WIDTH, cx, target_x, e_px, yaw_deg, servo_x_deg_, Xcenter_deg);
      
      // y angle
      if (detected_count % Y_INTERVAL ==0){
        const double cy = box.y + 0.5 * box.height;
        target_y = thirdsX(IMG_HEIGHT, thirds_target_, cy); //IMG_HEIGHT * 0.5;
        const double e_py = target_y - cy;
        const double pitch_deg = pixelDyToPitchDeg(e_py, (double)IMG_HEIGHT, vfov_deg);
        double Y_servo = Ycenter_deg + pitch_deg;
        servo_y_deg_ = std::clamp(Y_servo, 0.0, 180.0);
        Picth_publishState(static_cast<float>(servo_y_deg_));
        //RCLCPP_INFO(this->get_logger(),
        //"y is [thirds] H=%d | bbox_cy=%.1f -> target_y=%.1f | e_py=%.1f | pitch=%.2f° | servo_y_deg_=%.2f°, Ycenter_deg|=%.2f°",
        //IMG_HEIGHT, cy, target_y, e_py, pitch_deg, servo_y_deg_, Ycenter_deg);
      }
      ++detected_count;
      saveThirdsOverlayIfNeeded(frame, box, frame_id, "dd_thirds_"); 

    } else {
      const auto& all = g_sorter.all_tracks(); // contains predicted boxes (KF.predict() already ran in update)
      const sort::Track* best = nullptr;

      for (const auto& t : all) {
        if (!best ||
            t.hits > best->hits ||
            (t.hits == best->hits && t.time_since_update < best->time_since_update)) {
          best = &t;
        }
      }

      if (best && best->time_since_update <= AGE_GATE) {
        cv::Rect2d pred_box = best->box;
        if (pred_box.area() > 1.0) {
          
          // X
          const double cx = pred_box.x + 0.5 * pred_box.width;
          target_x = thirdsX(IMG_WIDTH, thirds_target_, cx);
          const double e_px = target_x - cx;
          const double yaw_deg = pixelDxToYawDeg(e_px, (double)IMG_WIDTH, hfov_deg);
          double X_servo = Xcenter_deg + yaw_deg;
          servo_x_deg_ =  std::clamp(X_servo, 0.0, 180.0);
          Yaw_publishState(static_cast<float>(servo_x_deg_));

          //RCLCPP_INFO(this->get_logger(),
          //"x is [thirds] W=%d | bbox_cx=%.1f -> target_x=%.1f | e_px=%.1f | yaw=%.2f° | servo_x_deg_=%.2f°, Xcenter_deg|=%.2f°",
          //IMG_WIDTH, cx, target_x, e_px, yaw_deg, servo_x_deg_, Xcenter_deg);
        
          // Y
          if (detected_count % Y_INTERVAL ==0){
            const double cy = pred_box.y + 0.5 * pred_box.height;
            target_y = thirdsX(IMG_HEIGHT, thirds_target_, cy); 
            const double e_py = target_y - cy;
            const double pitch_deg = pixelDyToPitchDeg(e_py, (double)IMG_HEIGHT, vfov_deg);
            double Y_servo = Ycenter_deg + pitch_deg;
            servo_y_deg_ = std::clamp(Y_servo, 0.0, 180.0);
            Picth_publishState(static_cast<float>(servo_y_deg_));
            //RCLCPP_INFO(this->get_logger(),
            //"y is [thirds] H=%d | bbox_cy=%.1f -> target_y=%.1f | e_py=%.1f | pitch=%.2f° | servo_y_deg_=%.2f°, Ycenter_deg|=%.2f°",
            //IMG_HEIGHT, cy, target_y, e_py, pitch_deg, servo_y_deg_, Ycenter_deg);
          }
          ++detected_count;
          saveThirdsOverlayIfNeeded(frame, pred_box, frame_id, "dp_thirds_"); 
        }
      }
    }
    ++frame_id; 
  } 
}

void OnnxInferenceNode::Yaw_publishState(float yaw_deg)
{
  custom_msgs::msg::AbsResult m;
  m.x_angle = yaw_deg;
  m.y_angle = 0;
  RCLCPP_INFO(this->get_logger(), "Publishing servo x: %.2f°", m.x_angle);
  pub_abs_->publish(m);
  if (!wait_for_ack_ms(ARK_TIME)) {   // tune timeout
    RCLCPP_WARN(get_logger(), "px3 ACK timeout; continuing");
  }
}

void OnnxInferenceNode::Picth_publishState(float pitch_deg)
{
  custom_msgs::msg::AbsResult m;
  m.x_angle = 0;
  m.y_angle = pitch_deg;
  RCLCPP_INFO(this->get_logger(), "Publishing servo ,y: %.2f°", m.y_angle);
  pub_abs_->publish(m);
        
  if (!wait_for_ack_ms(ARK_TIME)) {   // tune timeout
    RCLCPP_WARN(get_logger(), "px3 ACK timeout; continuing");
  }
}

}  // namespace onnx_inference

int main(int argc, char * argv[])
{
  rclcpp::NodeOptions options;
  rclcpp::init(argc, argv);
  auto node = std::make_shared<onnx_inference::OnnxInferenceNode>();
  rclcpp::ExecutorOptions opts;
  rclcpp::executors::MultiThreadedExecutor exec(opts, /*number_of_threads=*/4);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}

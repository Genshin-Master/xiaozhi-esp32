#include "esp_log.h"
#include "board.h"
#include "Network_Test.h"

void Tcp_Test()
{
    ESP_LOGI("Network_Test", "Starting TCP Test");
    auto &board = Board::GetInstance();
    auto network = board.GetNetwork();
    if (!network)
    {
        ESP_LOGE("Network_Test", "No network interface available");
        return;
    }

    auto tcp = network->CreateTcp();
    if (!tcp->Connect("192.168.110.141", 8888))
    {
        ESP_LOGE("Network_Test", "Failed to connect to 192.168.110.141:8888");
        return;
    }

    std::string buff = "hello world111\r\n";
    tcp->Send(buff);

    tcp->OnStream([](const std::string &data)
                  { ESP_LOGI("Network_Test", "Received data: %s", data.c_str()); });

    tcp->OnDisconnected([]()
                        { ESP_LOGI("Network_Test", "TCP connection closed"); });
}

void Udp_Test()
{
    ESP_LOGI("Network_Test", "Starting UDP Test");
    auto &board = Board::GetInstance();
    auto network = board.GetNetwork();
    if (!network)
    {
        ESP_LOGE("Network_Test", "No network interface available");
        return;
    }

    auto udp = network->CreateUdp();
    if (!udp->Connect("192.168.110.141", 8888))
    {
        ESP_LOGE("Network_Test", "Failed to connect to 192.168.110.141:8888");
        return;
    }

    std::string buff = "hello UDP world\r\n";
    udp->Send(buff);
    ESP_LOGI("Network_Test", "UDP data sent");

    udp->OnMessage([](const std::string &data)
                   { ESP_LOGI("Network_Test", "Received UDP data: %s", data.c_str()); });
}

void Mqtt_Test()
{
    // 打印开始日志，便于在串口监视器中定位该测试的启动
    ESP_LOGI("Network_Test", "Starting MQTT Test");
    // 获取全局 Board 单例，用于访问网络接口等资源
    auto &board = Board::GetInstance();
    auto network = board.GetNetwork();
    if (!network)
    {
        // 如果没有可用的网络接口，记录错误并返回，避免空指针访问
        ESP_LOGE("Network_Test", "No network interface available");
        return;
    }

    // 使用 static 保存 MQTT 客户端的唯一指针，保证其生命周期
    // 超过本函数范围（回调在异步线程中触发，需要对象持续存在）
    static std::unique_ptr<Mqtt> mqtt = nullptr;
    mqtt = network->CreateMqtt();
    // 设置 MQTT KeepAlive（心跳）为 60 秒，避免长时间空闲导致连接被关闭
    mqtt->SetKeepAlive(60);
    // 连接参数：Broker 地址、端口、客户端 ID、用户名、密码
    // 端口 8883 表示使用 TLS 安全传输，内部会加载证书包进行服务器验证
    const char *broker = "ya7d1fda.ala.cn-hangzhou.emqxsl.cn";
    const int port = 8883; // SSL/TLS
    const char *client_id = "110";
    const char *username = "esp32";
    const char *password = "123123";

    // 订阅/发布主题：下行消息从 k230_to_esp 接收，上行消息发到 esp_to_k230
    const char *sub_topic = "k230_to_esp";
    const char *pub_topic = "esp_to_k230";

    // 设置回调：捕获原始指针而非 unique_ptr，避免复制被删除的拷贝构造
    Mqtt *mqtt_ptr = mqtt.get();
    mqtt->OnConnected([mqtt_ptr, sub_topic, pub_topic]()
                      {
        // 连接建立后的处理：订阅主题并发布一条示例消息
        ESP_LOGI("Network_Test", "MQTT connected");
        // 订阅主题（QoS 0），记录成功/失败日志
        if (!mqtt_ptr->Subscribe(sub_topic, 0)) 
        {
            ESP_LOGE("Network_Test", "Subscribe failed: %s", sub_topic);
        } else {
            ESP_LOGI("Network_Test", "Subscribed: %s", sub_topic);
        }
        // 发布简单文本消息到指定主题（QoS 0），记录成功/失败日志
        if (!mqtt_ptr->Publish(pub_topic, "Hello from ESP32", 0)) {
            ESP_LOGE("Network_Test", "Publish failed: %s", pub_topic);
        } else {
            ESP_LOGI("Network_Test", "Published: %s", pub_topic);
        } });

    // 连接断开时的通知回调（例如网络异常或远端关闭），仅打印日志
    mqtt->OnDisconnected([]()
                         { ESP_LOGI("Network_Test", "MQTT disconnected"); });

    // 错误回调：打印错误信息字符串，便于诊断 TLS/网络等问题
    mqtt->OnError([](const std::string &err)
                  { ESP_LOGE("Network_Test", "MQTT error: %s", err.c_str()); });

    // 收到订阅主题的消息时的回调：打印主题与消息内容
    // 预处理：解析坐标 (X,Y)。支持格式：
    //  - "X=123,Y=456" / "X:123,Y:456"
    //  - "123,456" / "123 456"
    mqtt->OnMessage([](const std::string &topic, const std::string &message)
                    {
        ESP_LOGI("Network_Test", "Received MQTT message on topic %s: %s", topic.c_str(), message.c_str());

        auto parse_coords = [](const char* line, int* out_x, int* out_y) -> int 
        {
            int x = 0, y = 0, n = 0;
            if (sscanf(line, " X = %d , Y = %d ", &x, &y) == 2) n = 2;
            else if (sscanf(line, " X:%d , Y:%d ", &x, &y) == 2) n = 2;
            else if (sscanf(line, " %d , %d ", &x, &y) == 2) n = 2;
            else if (sscanf(line, " %d %d ", &x, &y) == 2) n = 2;
            if (n == 2) {
                if (out_x) *out_x = x;
                if (out_y) *out_y = y;
            }
            return n;
        };

        int x = 0, y = 0;
        if (parse_coords(message.c_str(), &x, &y) == 2) {
            ESP_LOGI("Network_Test", "Parsed coords from MQTT: X=%d, Y=%d", x, y);
            // TODO: 如需联动头部跟踪，可在此调用 head_tracker_update_target(x, y, true);
        } else {
            ESP_LOGW("Network_Test", "MQTT message not parsed as coords: '%s'", message.c_str());
        } });

    // 执行连接：依据上述参数初始化并启动 MQTT 客户端
    // Connect 内部会等待连接事件（带超时），返回 false 表示连接失败
    if (!mqtt->Connect(broker, port, client_id, username, password))
    {
        ESP_LOGE("Network_Test", "Failed to connect to MQTT broker");
        return;
    }
    // 连接流程已发起（实际成功与否由 OnConnected 回调确认）
    ESP_LOGI("Network_Test", "MQTT connect issued");
}
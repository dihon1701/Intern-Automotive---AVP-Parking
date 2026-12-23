
#include <rviz_common/panel.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <QFormLayout>
#include <QLabel>
#include <QTimer>
#include <QJsonDocument>
#include <QJsonArray>
#include <QProgressBar>
#include <QVBoxLayout>
#include <QGridLayout>
#include <QPushButton>
#include <QGroupBox>

#include <chrono>
#include <array>
#include <memory>
#include <cstdint>
#include <exception>

namespace avp_rviz_plugins
{

class VehicleStatePanel : public rviz_common::Panel
{
public:

    using Trigger = std_srvs::srv::Trigger;
    using TriggerClient = rclcpp::Client<Trigger>;

    explicit VehicleStatePanel(QWidget *parent = nullptr)
        : Panel(parent)
    {
        // ==========================================
        // 1. Main layout
        // ==========================================

        auto *layout = new QVBoxLayout(this);

        status_ = new QLabel("Waiting for telemetry");
        layout->addWidget(status_);

        auto *form = new QFormLayout();
        layout->addLayout(form);

        const char *names[] = {
            "Position X",
            "Position Y",
            "Yaw",
            "Velocity",
            "Steering",
            "Curvature",
            "Direction",
            "Total distance",
            "Traveled",
            "Remaining",
            "Progress",
            "Target",
            "Planning",
            "Playback",
            "Goal distance",
            "Goal yaw error"
        };

        for (size_t i = 0; i < labels_.size(); ++i)
        {
            labels_[i] = new QLabel("--");
            form->addRow(names[i], labels_[i]);
        }

        // ==========================================
        // 2. Progress bar
        // ==========================================

        bar_ = new QProgressBar();
        bar_->setRange(0, 1000);
        bar_->setFormat("%p%");
        layout->addWidget(bar_);

        // ==========================================
        // 3. Playback Control
        // ==========================================

        auto *control_group =
            new QGroupBox("Playback Control");

        auto *control_layout =
            new QGridLayout(control_group);

        start_button_ =
            new QPushButton("Start / Resume");

        pause_button_ =
            new QPushButton("Pause");

        reset_button_ =
            new QPushButton("Reset");

        replay_button_ =
            new QPushButton("Replay");

        control_layout->addWidget(
            start_button_, 0, 0);

        control_layout->addWidget(
            pause_button_, 0, 1);

        control_layout->addWidget(
            reset_button_, 1, 0);

        control_layout->addWidget(
            replay_button_, 1, 1);

        control_status_ =
            new QLabel("Control: Waiting for services");

        control_status_->setWordWrap(true);

        control_layout->addWidget(
            control_status_, 2, 0, 1, 2);

        layout->addWidget(control_group);

        layout->addWidget(
            new QLabel("Simulated playback | map frame"));

        layout->addStretch();

        // ==========================================
        // 4. ROS2 Node
        // ==========================================

        node_ = std::make_shared<rclcpp::Node>(
            "avp_vehicle_state_panel");

        // ==========================================
        // 5. ROS2 Service Clients
        // ==========================================

        start_client_ =
            node_->create_client<Trigger>(
                "/avp/playback/start");

        pause_client_ =
            node_->create_client<Trigger>(
                "/avp/playback/pause");

        reset_client_ =
            node_->create_client<Trigger>(
                "/avp/playback/reset");

        replay_client_ =
            node_->create_client<Trigger>(
                "/avp/playback/replay");

        // ==========================================
        // 6. Button callbacks
        // ==========================================

        connect(
            start_button_,
            &QPushButton::clicked,
            this,
            [this]()
            {
                send_command(
                    start_client_, "Start / Resume");
            });

        connect(
            pause_button_,
            &QPushButton::clicked,
            this,
            [this]()
            {
                send_command(
                    pause_client_, "Pause");
            });

        connect(
            reset_button_,
            &QPushButton::clicked,
            this,
            [this]()
            {
                send_command(
                    reset_client_, "Reset");
            });

        connect(
            replay_button_,
            &QPushButton::clicked,
            this,
            [this]()
            {
                send_command(
                    replay_client_, "Replay");
            });

        // ==========================================
        // 7. Telemetry subscription
        // ==========================================

        sub_ =
            node_->create_subscription<std_msgs::msg::String>(
                "/avp/planning/vehicle_telemetry",

                rclcpp::QoS(1)
                    .reliable()
                    .transient_local(),

                [this](
                    std_msgs::msg::String::ConstSharedPtr msg)
                {
                    auto doc = QJsonDocument::fromJson(
                        QByteArray::fromStdString(msg->data));

                    if (!doc.isArray() ||
                        doc.array().size() != 16)
                    {
                        return;
                    }

                    auto a = doc.array();

                    for (int i = 0; i < 16; ++i)
                    {
                        if (!a[i].isString())
                        {
                            return;
                        }
                    }

                    for (int i = 0; i < 16; ++i)
                    {
                        labels_[i]->setText(
                            a[i].toString());
                    }

                    bool ok = false;

                    auto v = a[10].toString();
                    v.remove('%');

                    double percent = v.toDouble(&ok);

                    if (ok)
                    {
                        bar_->setValue(
                            qBound(
                                0,
                                int(percent * 10),
                                1000));
                    }

                    playback_phase_ = a[13].toString();

                    last_ =
                        std::chrono::steady_clock::now();

                    received_ = true;

                    status_->setText(
                        "LIVE | simulated telemetry");

                    update_buttons();
                });

        // ==========================================
        // 8. ROS2 Executor and Qt Timer
        // ==========================================

        executor_.add_node(node_);

        timer_ = new QTimer(this);

        connect(
            timer_,
            &QTimer::timeout,
            this,
            [this]()
            {
                executor_.spin_some(
                    std::chrono::milliseconds(5));

                if (received_ &&
                    !telemetry_fresh())
                {
                    status_->setText(
                        "STALE | last received values");
                }

                check_command_timeout();
                update_buttons();
            });

        timer_->start(100);

        update_buttons();
    }

    ~VehicleStatePanel() override
    {
        timer_->stop();

        if (pending_client_)
        {
            pending_client_->remove_pending_request(
                pending_request_id_);
        }

        executor_.remove_node(node_);
    }

private:

    // ==============================================
    // 9. Check telemetry freshness
    // ==============================================

    bool telemetry_fresh() const
    {
        return received_ &&
            (
                std::chrono::steady_clock::now() - last_
                <= std::chrono::seconds(2)
            );
    }

    // ==============================================
    // 10. Update button availability
    // ==============================================

    void update_buttons()
    {
        const bool ready =
            telemetry_fresh() && !command_pending_;

        start_button_->setEnabled(
            ready &&
            start_client_->service_is_ready() &&
            (
                playback_phase_ == "WAITING" ||
                playback_phase_ == "PAUSED"
            ));

        pause_button_->setEnabled(
            ready &&
            pause_client_->service_is_ready() &&
            playback_phase_ == "RUNNING");

        reset_button_->setEnabled(
            ready &&
            reset_client_->service_is_ready());

        replay_button_->setEnabled(
            ready &&
            replay_client_->service_is_ready());

        if (!control_initialized_ &&
            telemetry_fresh() &&
            start_client_->service_is_ready() &&
            pause_client_->service_is_ready() &&
            reset_client_->service_is_ready() &&
            replay_client_->service_is_ready())
        {
            control_status_->setText("Control: Ready");
            control_initialized_ = true;
        }
    }

    // ==============================================
    // 11. Send asynchronous ROS2 Service request
    // ==============================================

    void send_command(
        const TriggerClient::SharedPtr &client,
        const QString &command)
    {
        if (command_pending_)
        {
            return;
        }

        if (!telemetry_fresh())
        {
            control_status_->setText(
                "Control: Telemetry unavailable");

            return;
        }

        if (!client->service_is_ready())
        {
            control_status_->setText(
                "Control: Service unavailable");

            update_buttons();
            return;
        }

        command_pending_ = true;

        command_started_ =
            std::chrono::steady_clock::now();

        pending_client_ = client;

        control_status_->setText(
            "Control: Sending " + command + "...");

        update_buttons();

        auto request =
            std::make_shared<Trigger::Request>();

        try
        {
            auto result = client->async_send_request(
                request,

                [this](TriggerClient::SharedFuture future)
                {
                    command_pending_ = false;
                    pending_client_.reset();

                    try
                    {
                        auto response = future.get();

                        QString message =
                            QString::fromStdString(
                                response->message);

                        if (response->success)
                        {
                            control_status_->setText(
                                "Control: OK | " + message);
                        }
                        else
                        {
                            control_status_->setText(
                                "Control: Rejected | " + message);
                        }
                    }
                    catch (const std::exception &e)
                    {
                        control_status_->setText(
                            QString("Control: Error | ") +
                            QString::fromUtf8(e.what()));
                    }

                    update_buttons();
                });

            pending_request_id_ = result.request_id;
        }
        catch (const std::exception &e)
        {
            command_pending_ = false;
            pending_client_.reset();

            control_status_->setText(
                QString("Control: Error | ") +
                QString::fromUtf8(e.what()));

            update_buttons();
        }
    }

    // ==============================================
    // 12. Service request timeout
    // ==============================================

    void check_command_timeout()
    {
        if (!command_pending_)
        {
            return;
        }

        if (
            std::chrono::steady_clock::now() -
                command_started_
            > std::chrono::seconds(3)
        )
        {
            if (pending_client_)
            {
                pending_client_->remove_pending_request(
                    pending_request_id_);
            }

            pending_client_.reset();
            command_pending_ = false;

            control_status_->setText(
                "Control: Timeout | Check playback state");

            update_buttons();
        }
    }

    // ==============================================
    // 13. Member variables
    // ==============================================

    std::array<QLabel *, 16> labels_{};

    QLabel *status_;
    QLabel *control_status_;

    QProgressBar *bar_;
    QTimer *timer_;

    QPushButton *start_button_;
    QPushButton *pause_button_;
    QPushButton *reset_button_;
    QPushButton *replay_button_;

    rclcpp::Node::SharedPtr node_;

    rclcpp::Subscription<
        std_msgs::msg::String>::SharedPtr sub_;

    TriggerClient::SharedPtr start_client_;
    TriggerClient::SharedPtr pause_client_;
    TriggerClient::SharedPtr reset_client_;
    TriggerClient::SharedPtr replay_client_;

    TriggerClient::SharedPtr pending_client_;

    rclcpp::executors::SingleThreadedExecutor executor_;

    QString playback_phase_ = "UNKNOWN";

    bool received_ = false;
    bool command_pending_ = false;
    bool control_initialized_ = false;

    int64_t pending_request_id_ = 0;

    std::chrono::steady_clock::time_point last_;

    std::chrono::steady_clock::time_point command_started_;
};

}  // namespace avp_rviz_plugins

PLUGINLIB_EXPORT_CLASS(
    avp_rviz_plugins::VehicleStatePanel,
    rviz_common::Panel)

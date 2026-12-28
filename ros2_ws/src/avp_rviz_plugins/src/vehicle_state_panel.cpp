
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
#include <QScrollArea>
#include <QWidget>
#include <QFrame>
#include <QSizePolicy>
#include <QRadioButton>
#include <QButtonGroup>
#include <QSignalBlocker>
#include <QHBoxLayout>

#include <QJsonObject>
#include <QTableWidget>
#include <QHeaderView>
#include <QFontMetrics>
#include <QAbstractItemView>
#include <cmath>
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

        auto *outer_layout = new QVBoxLayout(this);

        outer_layout->setContentsMargins(0, 0, 0, 0);
        outer_layout->setSpacing(0);

        auto *scroll_area = new QScrollArea(this);

        scroll_area->setWidgetResizable(true);

        scroll_area->setVerticalScrollBarPolicy(
            Qt::ScrollBarAsNeeded);

        scroll_area->setHorizontalScrollBarPolicy(
            Qt::ScrollBarAsNeeded);

        scroll_area->setFrameShape(
            QFrame::NoFrame);

        scroll_area->setSizePolicy(
            QSizePolicy::Expanding,
            QSizePolicy::Expanding);

        scroll_area->setMinimumSize(0, 0);

        auto *content_widget = new QWidget();

        auto *layout = new QVBoxLayout(
            content_widget);

        layout->setContentsMargins(6, 6, 6, 6);
        layout->setSpacing(4);

        scroll_area->setWidget(content_widget);

        outer_layout->addWidget(scroll_area);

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

        auto *trajectory_group =
            new QGroupBox("Trajectory Selection");

        auto *trajectory_layout =
            new QVBoxLayout(trajectory_group);

        auto *selection_layout =
            new QHBoxLayout();

        baseline_button_ =
            new QRadioButton("Baseline");

        optimized_button_ =
            new QRadioButton("Optimized");

        trajectory_buttons_ =
            new QButtonGroup(this);

        trajectory_buttons_->addButton(
            baseline_button_);

        trajectory_buttons_->addButton(
            optimized_button_);

        selection_layout->addWidget(
            baseline_button_);

        selection_layout->addWidget(
            optimized_button_);

        trajectory_layout->addLayout(
            selection_layout);

        trajectory_status_ =
            new QLabel("Selected: --");

        trajectory_layout->addWidget(
            trajectory_status_);

        auto *quality_group =
            new QGroupBox("Path Quality Comparison");

        auto *quality_layout =
            new QVBoxLayout(quality_group);

        quality_status_ =
            new QLabel("Waiting for quality metrics");

        quality_status_->setWordWrap(true);

        quality_layout->addWidget(quality_status_);

        quality_table_ = new QTableWidget(8, 4);

        quality_table_->setHorizontalHeaderLabels(
            {"Metric", "Baseline", "Optimized", "Change"});

        const QStringList metric_names = {
            "Length (m)",
            "Max curv. (1/m)",
            "Curv. jump (1/m)",
            "Curv. TV (1/m)",
            "Steer jump (deg)",
            "Steer TV (deg)",
            "Point count",
            "Steering count"
        };

        for (int row = 0; row < quality_table_->rowCount(); ++row)
        {
            quality_table_->setItem(
                row, 0,
                new QTableWidgetItem(metric_names[row]));

            for (int col = 1; col < 4; ++col)
            {
                auto *item = new QTableWidgetItem("N/A");

                item->setTextAlignment(
                    Qt::AlignRight | Qt::AlignVCenter);

                quality_table_->setItem(row, col, item);
            }
        }

        quality_table_->setEditTriggers(
            QAbstractItemView::NoEditTriggers);

        quality_table_->setSelectionMode(
            QAbstractItemView::NoSelection);

        quality_table_->verticalHeader()->setVisible(false);

        auto *quality_header =
            quality_table_->horizontalHeader();

        quality_header->setSectionResizeMode(
            QHeaderView::ResizeToContents);

        quality_header->setStretchLastSection(true);

        quality_table_->setWordWrap(false);

        const auto cell_font_metrics =
            quality_table_->fontMetrics();

        const auto header_font_metrics =
            quality_header->fontMetrics();

        // Compact rows, while preserving readable text.
        const int row_height = qMax(
            24,
            cell_font_metrics.height() + 8);

        quality_table_->verticalHeader()
            ->setSectionResizeMode(QHeaderView::Fixed);

        quality_table_->verticalHeader()
            ->setDefaultSectionSize(row_height);

        // Reserve sufficient height for every metric.
        const int table_height =
            quality_header->sizeHint().height()
            + quality_table_->rowCount() * row_height
            + 2 * quality_table_->frameWidth()
            + 6;

        quality_table_->setFixedHeight(table_height);

        // Reserve sufficient width for metric names
        // and typical numeric comparison values.
        int metric_width =
            header_font_metrics.horizontalAdvance("Metric");

        for (const auto &name : metric_names)
        {
            metric_width = qMax(
                metric_width,
                cell_font_metrics.horizontalAdvance(name));
        }

        const int baseline_width = qMax(
            header_font_metrics.horizontalAdvance("Baseline"),
            cell_font_metrics.horizontalAdvance("0.301895"));

        const int optimized_width = qMax(
            header_font_metrics.horizontalAdvance("Optimized"),
            cell_font_metrics.horizontalAdvance("0.301895"));

        const int change_width = qMax(
            header_font_metrics.horizontalAdvance("Change"),
            cell_font_metrics.horizontalAdvance("-100.00%"));

        quality_table_->setMinimumWidth(
            metric_width
            + baseline_width
            + optimized_width
            + change_width
            + 48
            + 2 * quality_table_->frameWidth());

        quality_table_->setHorizontalScrollBarPolicy(
            Qt::ScrollBarAsNeeded);

        quality_table_->setVerticalScrollBarPolicy(
            Qt::ScrollBarAsNeeded);

        quality_layout->addWidget(quality_table_);

        trajectory_layout->addWidget(quality_group);

        layout->addWidget(trajectory_group);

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

        baseline_client_ =
            node_->create_client<Trigger>(
                "/avp/playback/select_baseline");

        optimized_client_ =
            node_->create_client<Trigger>(
                "/avp/playback/select_optimized");

        // ==========================================
        // 6. Button callbacks
        // ==========================================

        connect(
            baseline_button_,
            &QRadioButton::clicked,
            this,
            [this]()
            {
                // Restore authoritative telemetry state.
                sync_trajectory_selection();

                if (trajectory_selection_allowed())
                {
                    send_command(
                        baseline_client_,
                        "Select Baseline");
                }
            });

        connect(
            optimized_button_,
            &QRadioButton::clicked,
            this,
            [this]()
            {
                sync_trajectory_selection();

                if (trajectory_selection_allowed())
                {
                    send_command(
                        optimized_client_,
                        "Select Optimized");
                }
            });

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

                    const QString planning =
                        a[12].toString();

                    if (planning.startsWith("BASELINE |"))
                    {
                        active_trajectory_ = "BASELINE";
                    }
                    else if (
                        planning.startsWith("OPTIMIZED |"))
                    {
                        active_trajectory_ = "OPTIMIZED";
                    }
                    else
                    {
                        active_trajectory_ = "UNKNOWN";
                    }

                    sync_trajectory_selection();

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

        quality_sub_ =
            node_->create_subscription<std_msgs::msg::String>(
                "/avp/planning/quality_metrics",
                rclcpp::QoS(1)
                    .reliable()
                    .transient_local(),
                [this](
                    std_msgs::msg::String::ConstSharedPtr msg)
                {
                    receive_quality_metrics(msg);
                });

        planning_status_sub_ =
            node_->create_subscription<std_msgs::msg::String>(
                "/avp/planning/status",
                rclcpp::QoS(1)
                    .reliable()
                    .transient_local(),
                [this](
                    std_msgs::msg::String::ConstSharedPtr msg)
                {
                    receive_planning_status(msg);
                });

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

    bool trajectory_selection_allowed() const
    {
        return telemetry_fresh() &&
            !command_pending_ &&
            (
                playback_phase_ == "WAITING" ||
                playback_phase_ == "PAUSED" ||
                playback_phase_ == "COMPLETE"
            );
    }

    void sync_trajectory_selection()
    {
        const QSignalBlocker block_baseline(
            baseline_button_);

        const QSignalBlocker block_optimized(
            optimized_button_);

        trajectory_buttons_->setExclusive(false);

        baseline_button_->setChecked(
            active_trajectory_ == "BASELINE");

        optimized_button_->setChecked(
            active_trajectory_ == "OPTIMIZED");

        trajectory_buttons_->setExclusive(true);

        if (active_trajectory_ == "BASELINE")
        {
            trajectory_status_->setText(
                "Selected: BASELINE");


        }
        else if (active_trajectory_ == "OPTIMIZED")
        {
            trajectory_status_->setText(
                "Selected: OPTIMIZED");


        }
        else
        {
            trajectory_status_->setText(
                "Selection unavailable");

        }
    }

    bool quality_fresh() const
    {
        const auto now =
            std::chrono::steady_clock::now();

        return quality_received_ &&
            planning_status_received_ &&
            now - quality_last_ <=
                std::chrono::seconds(3) &&
            now - planning_status_last_ <=
                std::chrono::seconds(3);
    }

    bool quality_ready() const
    {
        return telemetry_fresh() &&
            quality_fresh() &&
            planning_state_ == "READY" &&
            quality_revision_ == planning_revision_ &&
            quality_metrics_["BASELINE"].isObject();
    }

    void receive_quality_metrics(
        std_msgs::msg::String::ConstSharedPtr msg)
    {
        const auto doc = QJsonDocument::fromJson(
            QByteArray::fromStdString(msg->data));

        if (!doc.isObject())
        {
            return;
        }

        const auto obj = doc.object();

        if (!obj["revision"].isDouble() ||
            !obj["metrics"].isObject())
        {
            return;
        }

        quality_revision_ =
            obj["revision"].toInt(-1);

        quality_metrics_ =
            obj["metrics"].toObject();

        quality_received_ = true;

        quality_last_ =
            std::chrono::steady_clock::now();

        update_quality_table();
    }

    void receive_planning_status(
        std_msgs::msg::String::ConstSharedPtr msg)
    {
        const auto doc = QJsonDocument::fromJson(
            QByteArray::fromStdString(msg->data));

        if (!doc.isObject())
        {
            return;
        }

        const auto obj = doc.object();

        if (!obj["revision"].isDouble() ||
            !obj["status"].isString())
        {
            return;
        }

        planning_revision_ =
            obj["revision"].toInt(-1);

        planning_state_ =
            obj["status"].toString();

        planning_status_received_ = true;

        planning_status_last_ =
            std::chrono::steady_clock::now();

        update_quality_table();
    }

    void clear_quality_table(const QString &reason)
    {
        quality_status_->setText(reason);

        for (int row = 0; row < quality_table_->rowCount(); ++row)
        {
            for (int col = 1; col < 4; ++col)
            {
                quality_table_->item(row, col)
                    ->setText("N/A");
            }
        }
    }

    void update_quality_table()
    {
        if (!telemetry_fresh() || !quality_fresh())
        {
            clear_quality_table(
                "Quality metrics unavailable / stale");
            return;
        }

        if (planning_state_ != "READY")
        {
            clear_quality_table(
                "Planning: " + planning_state_);
            return;
        }

        if (quality_revision_ != planning_revision_)
        {
            clear_quality_table(
                "Waiting for current scenario metrics");
            return;
        }

        if (!quality_ready())
        {
            clear_quality_table(
                "No valid trajectory metrics");
            return;
        }

        const auto baseline =
            quality_metrics_["BASELINE"].toObject();

        const auto optimized =
            quality_metrics_["OPTIMIZED"].toObject();

        quality_status_->setText(
            QString("Scenario revision: %1 | %2")
                .arg(quality_revision_)
                .arg(optimized.isEmpty()
                    ? "Baseline only"
                    : "Baseline vs Optimized"));

        const std::array<const char *, 8> keys = {
            "length_m",
            "max_abs_curvature",
            "max_curvature_jump",
            "total_curvature_variation",
            "max_steering_jump_deg",
            "total_steering_variation_deg",
            "point_count",
            "steering_count"
        };

        const std::array<int, 8> decimals = {
            3, 6, 6, 6, 3, 3, 0, 0
        };

        for (int row = 0; row < quality_table_->rowCount(); ++row)
        {
            const QString key =
                QString::fromLatin1(keys[row]);

            const auto bv = baseline.value(key);
            const auto ov = optimized.value(key);

            const bool has_b =
                bv.isDouble() &&
                std::isfinite(bv.toDouble());

            const bool has_o =
                ov.isDouble() &&
                std::isfinite(ov.toDouble());

            const double b = bv.toDouble();
            const double o = ov.toDouble();

            quality_table_->item(row, 1)->setText(
                has_b
                    ? QString::number(b, 'f', decimals[row])
                    : QString("N/A"));

            quality_table_->item(row, 2)->setText(
                has_o
                    ? QString::number(o, 'f', decimals[row])
                    : QString("N/A"));

            QString change = "N/A";

            if (has_b && has_o)
            {
                if (row == 6)
                {
                    const double delta = o - b;

                    change =
                        (delta > 0.0 ? QString("+") : QString(""))
                        + QString::number(delta, 'f', 0);
                }
                else if (std::abs(b) > 1e-12)
                {
                    const double percent =
                        100.0 * (o - b) / b;

                    change =
                        (percent > 0.0 ? QString("+") : QString(""))
                        + QString::number(percent, 'f', 2)
                        + "%";
                }
                else if (std::abs(o) <= 1e-12)
                {
                    change = "0.00%";
                }
            }

            quality_table_->item(row, 3)
                ->setText(change);
        }
    }

    void update_buttons()
    {
        update_quality_table();

        const bool interactive_backend =
            planning_status_received_;

        const bool path_available =
            !interactive_backend ||
            quality_ready();

        const bool ready =
            telemetry_fresh() &&
            !command_pending_ &&
            path_available;

        const bool selection_ready =
            trajectory_selection_allowed() &&
            path_available;

        baseline_button_->setEnabled(
            selection_ready &&
            baseline_client_->service_is_ready() &&
            active_trajectory_ != "BASELINE");

        optimized_button_->setEnabled(
            selection_ready &&
            optimized_client_->service_is_ready() &&
            (!interactive_backend ||
             quality_metrics_["OPTIMIZED"].isObject()) &&
            active_trajectory_ != "OPTIMIZED");

        if (!telemetry_fresh())
        {
            trajectory_status_->setText(
                "Selected: telemetry unavailable");

        }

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

    QRadioButton *baseline_button_;
    QRadioButton *optimized_button_;

    QButtonGroup *trajectory_buttons_;

    QLabel *trajectory_status_;
    QLabel *quality_status_;
    QTableWidget *quality_table_;

    rclcpp::Subscription<
        std_msgs::msg::String>::SharedPtr quality_sub_;

    rclcpp::Subscription<
        std_msgs::msg::String>::SharedPtr planning_status_sub_;

    QJsonObject quality_metrics_;

    QString planning_state_ = "UNKNOWN";

    int quality_revision_ = -1;
    int planning_revision_ = -1;

    bool quality_received_ = false;
    bool planning_status_received_ = false;

    std::chrono::steady_clock::time_point quality_last_;
    std::chrono::steady_clock::time_point planning_status_last_;

    rclcpp::Node::SharedPtr node_;

    rclcpp::Subscription<
        std_msgs::msg::String>::SharedPtr sub_;

    TriggerClient::SharedPtr start_client_;
    TriggerClient::SharedPtr pause_client_;
    TriggerClient::SharedPtr reset_client_;
    TriggerClient::SharedPtr replay_client_;

    TriggerClient::SharedPtr baseline_client_;
    TriggerClient::SharedPtr optimized_client_;

    TriggerClient::SharedPtr pending_client_;

    rclcpp::executors::SingleThreadedExecutor executor_;

    QString playback_phase_ = "UNKNOWN";

    QString active_trajectory_ = "UNKNOWN";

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

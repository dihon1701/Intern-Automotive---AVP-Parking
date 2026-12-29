#include <rviz_common/panel.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QDoubleSpinBox>
#include <QComboBox>
#include <QLineEdit>
#include <QRadioButton>
#include <QCheckBox>
#include <QScrollArea>
#include <QFrame>
#include <QTimer>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QSet>
#include <QSignalBlocker>
#include <QUuid>

#include <array>
#include <chrono>
#include <memory>
#include <functional>
#include <exception>

namespace avp_rviz_plugins
{

class PlanningControlPanel : public rviz_common::Panel
{
public:

    using String = std_msgs::msg::String;
    using Trigger = std_srvs::srv::Trigger;
    using SetBool = std_srvs::srv::SetBool;
    using Clock = std::chrono::steady_clock;

    explicit PlanningControlPanel(QWidget *parent = nullptr)
        : Panel(parent)
    {
        // ==========================================
        // 1. Scrollable main layout
        // ==========================================

        auto *outer = new QVBoxLayout(this);
        outer->setContentsMargins(0, 0, 0, 0);

        auto *scroll = new QScrollArea(this);
        scroll->setWidgetResizable(true);
        scroll->setFrameShape(QFrame::NoFrame);

        auto *content = new QWidget();
        auto *layout = new QVBoxLayout(content);

        layout->setContentsMargins(6, 6, 6, 6);
        layout->setSpacing(6);

        scroll->setWidget(content);
        outer->addWidget(scroll);

        connection_label_ =
            new QLabel("Waiting for scenario state");

        layout->addWidget(connection_label_);

        // ==========================================
        // 2. Start pose
        // ==========================================

        auto *pose_group = new QGroupBox("Start Pose");
        auto *pose_layout = new QFormLayout(pose_group);

        x_ = create_spinbox(-1000.0, 1000.0, 4.0, " m");
        y_ = create_spinbox(-1000.0, 1000.0, 8.0, " m");
        yaw_ = create_spinbox(-180.0, 180.0, 0.0, " deg");

        drop_off_selector_ = new QComboBox();

        drop_off_selector_->addItem(
            "Choose drop-off preset..."
        );

        pose_layout->addRow(
            "Drop-off", drop_off_selector_);

        pose_layout->addRow("X", x_);
        pose_layout->addRow("Y", y_);
        pose_layout->addRow("Yaw", yaw_);

        apply_pose_ = new QPushButton("Apply Start Pose");

        drop_off_validation_label_ =
            new QLabel("Waiting for backend");

        drop_off_validation_label_->setWordWrap(true);

        pose_layout->addRow(
            "Validation",
            drop_off_validation_label_);

        pose_layout->addRow(apply_pose_);

        layout->addWidget(pose_group);

        // ==========================================
        // 3. Parking scenario
        // ==========================================

        auto *parking_group =
            new QGroupBox("Parking Scenario");

        auto *parking_layout =
            new QVBoxLayout(parking_group);

        target_mode_ =
            new QRadioButton("Select Target");

        obstacle_mode_ =
            new QRadioButton("Edit Obstacles");

        target_mode_->setChecked(true);

        parking_layout->addWidget(target_mode_);
        parking_layout->addWidget(obstacle_mode_);

        auto *slots_layout = new QGridLayout();

        for (int i = 0; i < 12; ++i)
        {
            const QString id =
                QString("P%1").arg(i + 1, 2, 10, QChar('0'));

            auto *button = new QPushButton(id);

            button->setMinimumHeight(48);
            button->setMinimumWidth(42);

            slot_buttons_[i] = button;

            const int row = i < 6 ? 0 : 2;
            const int column = i % 6;

            slots_layout->addWidget(
                button, row, column);

            connect(
                button,
                &QPushButton::clicked,
                this,
                [this, id]()
                {
                    on_slot_clicked(id);
                });
        }

        auto *aisle = new QLabel("Driving aisle");
        aisle->setAlignment(Qt::AlignCenter);
        aisle->setMinimumHeight(30);

        aisle->setStyleSheet(
            "background:#64748b;"
            "color:white;"
            "border-radius:3px;");

        slots_layout->addWidget(
            aisle, 1, 0, 1, 6);

        parking_layout->addLayout(slots_layout);

        auto *legend = new QLabel(
            "<span style='color:#16a34a'>Available</span>"
            " | "
            "<span style='color:#dc2626'>Occupied</span>"
            " | "
            "<span style='color:#2563eb'>Target</span>");

        legend->setWordWrap(true);

        parking_layout->addWidget(legend);

        auto *scenario_form = new QFormLayout();

        target_label_ = new QLabel("--");
        occupied_label_ = new QLabel("--");
        revision_label_ = new QLabel("--");

        occupied_label_->setWordWrap(true);

        scenario_form->addRow("Target", target_label_);
        scenario_form->addRow("Occupied", occupied_label_);
        scenario_form->addRow("Revision", revision_label_);

        parking_layout->addLayout(scenario_form);

        layout->addWidget(parking_group);

        // ==========================================
        // 4. Planning options
        // ==========================================

        auto *options_group =
            new QGroupBox("Planning Options");

        auto *options_layout =
            new QFormLayout(options_group);

        parking_mode_selector_ = new QComboBox();

        parking_mode_selector_->addItem(
            "Forward Parking", "FORWARD");

        parking_mode_selector_->addItem(
            "Reverse Parking", "REVERSE");

        parking_mode_selector_->setCurrentIndex(-1);

        options_layout->addRow(
            "Parking mode", parking_mode_selector_);

        options_layout->addRow(
            "Motion policy",
            motion_policy_label_ = new QLabel("--"));

        options_layout->addRow(
            "Search timeout",
            search_timeout_label_ = new QLabel("--"));

        options_layout->addRow(
            "Overall timeout",
            overall_timeout_label_ = new QLabel("--"));

        smoothing_ =
            new QCheckBox("Enable Path Smoothing");

        smoothing_->setChecked(true);

        options_layout->addRow(smoothing_);

        layout->addWidget(options_group);

        // ==========================================
        // 5. Planning control
        // ==========================================

        plan_button_ = new QPushButton("Plan Path");

        plan_button_->setMinimumHeight(36);

        plan_button_->setStyleSheet(
            "QPushButton:enabled {"
            "background:#2563eb;"
            "color:white;"
            "font-weight:bold;"
            "border-radius:4px;"
            "}");

        reset_button_ =
            new QPushButton("Reset Scenario");

        layout->addWidget(plan_button_);
        layout->addWidget(reset_button_);

        // ==========================================
        // 6. Planning status
        // ==========================================

        auto *status_group =
            new QGroupBox("Planning Status");

        auto *status_layout =
            new QFormLayout(status_group);

        planning_label_ = new QLabel("--");
        elapsed_label_ = new QLabel("--");
        smoothing_label_ = new QLabel("--");
        available_label_ = new QLabel("--");
        playback_label_ = new QLabel("--");

        steering_threshold_label_ = new QLabel("N/A");
        steering_baseline_label_ = new QLabel("N/A");
        steering_optimized_label_ = new QLabel("N/A");
        steering_reduction_label_ = new QLabel("N/A");
        steering_active_label_ = new QLabel("N/A");

        steering_reduction_label_->setWordWrap(true);
        reason_label_ = new QLabel("--");

        smoothing_label_->setWordWrap(true);
        available_label_->setWordWrap(true);
        reason_label_->setWordWrap(true);

        status_layout->addRow(
            "Status", planning_label_);

        status_layout->addRow(
            "Elapsed", elapsed_label_);

        status_layout->addRow(
            "Smoothing", smoothing_label_);

        status_layout->addRow(
            "Trajectories", available_label_);

        status_layout->addRow(
            "Steering threshold",
            steering_threshold_label_);

        status_layout->addRow(
            "Steering count (base)",
            steering_baseline_label_);

        status_layout->addRow(
            "Steering count (opt)",
            steering_optimized_label_);

        status_layout->addRow(
            "Steering reduction",
            steering_reduction_label_);

        status_layout->addRow(
            "Active steer count",
            steering_active_label_);

        status_layout->addRow(
            "Playback", playback_label_);

        status_layout->addRow(
            "Reason", reason_label_);

        layout->addWidget(status_group);

        feedback_label_ =
            new QLabel("Waiting for backend");

        feedback_label_->setWordWrap(true);

        layout->addWidget(feedback_label_);
        layout->addStretch();

        // ==========================================
        // 7. ROS2 interfaces
        // ==========================================

        node_ = std::make_shared<rclcpp::Node>(
            "avp_planning_control_panel");

        command_pub_ = node_->create_publisher<String>(
            "/avp/scenario/command",
            rclcpp::QoS(10).reliable());

        plan_client_ = node_->create_client<SetBool>(
            "/avp/planning/plan");

        reset_client_ = node_->create_client<Trigger>(
            "/avp/scenario/reset");

        parking_mode_client_ =
            node_->create_client<SetBool>(
                "/avp/scenario/set_reverse_parking");

        auto qos = rclcpp::QoS(1)
            .reliable()
            .transient_local();

        scenario_sub_ =
            node_->create_subscription<String>(
                "/avp/scenario/state",
                qos,
                [this](String::ConstSharedPtr msg)
                {
                    receive_scenario(msg);
                });

        status_sub_ =
            node_->create_subscription<String>(
                "/avp/planning/status",
                qos,
                [this](String::ConstSharedPtr msg)
                {
                    receive_status(msg);
                });

        // ==========================================
        // 8. UI callbacks
        // ==========================================

        for (auto *spinbox : {x_, y_, yaw_})
        {
            auto *editor =
                spinbox->findChild<QLineEdit *>();

            if (editor)
            {
                connect(
                    editor,
                    &QLineEdit::textEdited,
                    this,
                    [this](const QString &)
                    {
                        pose_dirty_ = true;

                        feedback_label_->setText(
                            "Start pose edited. Press Apply.");

                        update_buttons();
                    });
            }

            connect(
                spinbox,
                qOverload<double>(
                    &QDoubleSpinBox::valueChanged),
                this,
                [this](double)
                {
                    pose_dirty_ = true;
                    feedback_label_->setText(
                        "Start pose edited. Press Apply.");
                    update_buttons();
                });
        }

        connect(
            drop_off_selector_,
            qOverload<int>(&QComboBox::activated),
            this,
            [this](int index)
            {
                if (!can_edit() ||
                    index <= 0 ||
                    index > drop_off_zones_.size())
                {
                    return;
                }

                const auto pose =
                    drop_off_zones_.at(index - 1).toObject();

                sync_pose(pose);

                pose_dirty_ = true;

                feedback_label_->setText(
                    "Drop-off preset loaded. Press Apply.");

                update_buttons();
            });

        connect(
            apply_pose_,
            &QPushButton::clicked,
            this,
            [this]()
            {
                for (auto *spinbox : {x_, y_, yaw_})
                {
                    if (!spinbox->hasAcceptableInput())
                    {
                        feedback_label_->setText(
                            "Invalid start pose input.");
                        return;
                    }

                    spinbox->interpretText();
                }

                QJsonObject command;

                command["operation"] = "set_start_pose";
                command["x"] = x_->value();
                command["y"] = y_->value();
                command["yaw_deg"] = yaw_->value();

                send_scenario_command(command);
            });

        connect(
            target_mode_,
            &QRadioButton::toggled,
            this,
            [this](bool)
            {
                update_buttons();
            });

        connect(
            parking_mode_selector_,
            qOverload<int>(&QComboBox::activated),
            this,
            [this](int index)
            {
                request_parking_mode(index);
            });

        connect(
            smoothing_,
            &QCheckBox::toggled,
            this,
            [this](bool checked)
            {
                if (parking_mode_ == "FORWARD")
                {
                    forward_smoothing_checked_ = checked;
                }
                else if (parking_mode_ == "REVERSE")
                {
                    reverse_smoothing_checked_ = checked;
                }
            });

        connect(
            plan_button_,
            &QPushButton::clicked,
            this,
            [this]()
            {
                request_plan();
            });

        connect(
            reset_button_,
            &QPushButton::clicked,
            this,
            [this]()
            {
                request_reset();
            });

        // ==========================================
        // 9. ROS2 executor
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

                check_timeout();
                update_buttons();
            });

        timer_->start(100);

        update_buttons();
    }

    ~PlanningControlPanel() override
    {
        timer_->stop();

        if (cancel_pending_)
        {
            cancel_pending_();
        }

        executor_.remove_node(node_);
    }

private:

    // ==========================================
    // 10. UI helpers
    // ==========================================

    QDoubleSpinBox *create_spinbox(
        double minimum,
        double maximum,
        double value,
        const QString &suffix)
    {
        auto *spinbox = new QDoubleSpinBox();

        spinbox->setRange(minimum, maximum);
        spinbox->setDecimals(3);
        spinbox->setSingleStep(0.1);
        spinbox->setSuffix(suffix);
        spinbox->setValue(value);
        spinbox->setKeyboardTracking(false);

        return spinbox;
    }

    bool fresh() const
    {
        const auto now = Clock::now();

        return scenario_received_ &&
            status_received_ &&
            now - last_scenario_ <=
                std::chrono::seconds(3) &&
            now - last_status_ <=
                std::chrono::seconds(3);
    }

    bool can_edit() const
    {
        return fresh() &&
            scenario_editable_ &&
            scenario_revision_ == status_revision_ &&
            planning_status_ != "PLANNING" &&
            playback_status_ != "RUNNING" &&
            !pending_ &&
            !awaiting_state_;
    }

    bool parking_mode_known() const
    {
        return parking_mode_ == "FORWARD" ||
            parking_mode_ == "REVERSE";
    }

    bool can_edit_parking_mode() const
    {
        return can_edit() &&
            parking_mode_known() &&
            parking_mode_editable_ &&
            playback_status_ != "PAUSED" &&
            parking_mode_client_->service_is_ready();
    }

    bool parking_mode_acknowledged() const
    {
        return parking_mode_ == requested_parking_mode_ &&
            scenario_revision_ > requested_revision_;
    }

    void sync_parking_mode()
    {
        const QSignalBlocker blocker(
            parking_mode_selector_);

        parking_mode_selector_->setCurrentIndex(
            parking_mode_selector_->findData(
                parking_mode_));
    }

    void sync_smoothing()
    {
        const QSignalBlocker blocker(smoothing_);

        smoothing_->setChecked(
            (parking_mode_ == "FORWARD" &&
             forward_smoothing_checked_) ||
            (parking_mode_ == "REVERSE" &&
             reverse_smoothing_checked_));
    }

    void receive_drop_off_state(
        const QJsonObject &obj)
    {
        const auto zones =
            obj["drop_off_zones"].toArray();

        if (!(zones == drop_off_zones_))
        {
            const QSignalBlocker blocker(
                drop_off_selector_);

            drop_off_zones_ = zones;

            drop_off_selector_->clear();

            drop_off_selector_->addItem(
                "Choose drop-off preset...");

            for (const auto &value : zones)
            {
                const auto zone = value.toObject();

                drop_off_selector_->addItem(
                    zone["id"].toString() +
                    " | Lanelet " +
                    QString::number(
                        zone["lanelet_id"].toInt()));
            }
        }

        const auto validation =
            obj["drop_off_validation"].toObject();

        drop_off_valid_ =
            validation["valid"].toBool(false);

        drop_off_id_ =
            validation["id"].toString();

        drop_off_reason_ =
            validation["reason"].toString();

        const auto options =
            obj["planning_options"].toObject();

        motion_policy_label_->setText(
            options["motion_policy"].toString("--"));

        search_timeout_label_->setText(
            options["search_timeout_sec"].isDouble()
            ? QString::number(
                options["search_timeout_sec"].toDouble(),
                'f', 1) + " s"
            : QString("--"));

        overall_timeout_label_->setText(
            options["overall_timeout_sec"].isDouble()
            ? QString::number(
                options["overall_timeout_sec"].toDouble(),
                'f', 1) + " s"
            : QString("--"));
    }

    void sync_pose(const QJsonObject &pose)
    {
        const QSignalBlocker bx(x_);
        const QSignalBlocker by(y_);
        const QSignalBlocker byaw(yaw_);

        x_->setValue(pose["x"].toDouble());
        y_->setValue(pose["y"].toDouble());
        yaw_->setValue(pose["yaw_deg"].toDouble());

        pose_dirty_ = false;
    }

    // ==========================================
    // 11. Receive scenario state
    // ==========================================

    void receive_scenario(
        String::ConstSharedPtr msg)
    {
        auto doc = QJsonDocument::fromJson(
            QByteArray::fromStdString(msg->data));

        if (!doc.isObject())
        {
            return;
        }

        const auto obj = doc.object();

        if (!obj["start"].isObject() ||
            !obj["occupied"].isArray() ||
            !obj["parking_ids"].isArray() ||
            !obj["target"].isString() ||
            !obj["revision"].isDouble() ||
            !obj["editable"].isBool())
        {
            return;
        }

        const auto pose = obj["start"].toObject();

        if (!pose["x"].isDouble() ||
            !pose["y"].isDouble() ||
            !pose["yaw_deg"].isDouble())
        {
            return;
        }

        const int revision =
            obj["revision"].toInt(-1);

        scenario_revision_ = revision;

        receive_drop_off_state(obj);

        scenario_editable_ =
            obj["editable"].toBool();

        parking_mode_ =
            obj["parking_mode"].toString();

        parking_mode_editable_ =
            obj["parking_mode_editable"].toBool(false);

        sync_parking_mode();

        if (awaiting_state_ &&
            waiting_for_mode_ &&
            parking_mode_acknowledged())
        {
            awaiting_state_ = false;
            waiting_for_mode_ = false;
        }

        target_ = obj["target"].toString();

        occupied_.clear();
        parking_ids_.clear();

        QStringList occupied_names;

        for (const auto &value :
            obj["occupied"].toArray())
        {
            occupied_.insert(value.toString());
            occupied_names.append(value.toString());
        }

        for (const auto &value :
            obj["parking_ids"].toArray())
        {
            parking_ids_.insert(value.toString());
        }

        target_label_->setText(target_);

        occupied_label_->setText(
            occupied_names.isEmpty()
            ? "None"
            : occupied_names.join(", "));

        revision_label_->setText(
            QString::number(scenario_revision_));

        const bool acknowledged =
            pending_ &&
            !pending_command_id_.isEmpty() &&
            obj["command_id"].toString() ==
                pending_command_id_;

        if (!scenario_received_ ||
            acknowledged ||
            !pose_dirty_)
        {
            sync_pose(pose);
        }

        if (acknowledged)
        {
            feedback_label_->setText(
                obj["message"].toString());

            pending_command_id_.clear();
            pending_ = false;
        }

        if (awaiting_state_ &&
            waiting_for_reset_ &&
            revision != requested_revision_)
        {
            awaiting_state_ = false;
            waiting_for_reset_ = false;
        }

        scenario_received_ = true;
        last_scenario_ = Clock::now();

        update_buttons();
    }

    // ==========================================
    // 12. Receive planning status
    // ==========================================

    void receive_status(
        String::ConstSharedPtr msg)
    {
        auto doc = QJsonDocument::fromJson(
            QByteArray::fromStdString(msg->data));

        if (!doc.isObject())
        {
            return;
        }

        const auto obj = doc.object();

        if (!obj["status"].isString() ||
            !obj["revision"].isDouble() ||
            !obj["playback"].isString())
        {
            return;
        }

        status_revision_ =
            obj["revision"].toInt(-1);

        planning_status_ =
            obj["status"].toString();

        playback_status_ =
            obj["playback"].toString();

        planning_label_->setText(planning_status_);

        if (planning_status_ == "READY")
        {
            planning_label_->setStyleSheet(
                "color:#16a34a;font-weight:bold;");
        }
        else if (planning_status_ == "FAILED")
        {
            planning_label_->setStyleSheet(
                "color:#dc2626;font-weight:bold;");
        }
        else if (planning_status_ == "PLANNING")
        {
            planning_label_->setStyleSheet(
                "color:#d97706;font-weight:bold;");
        }
        else
        {
            planning_label_->setStyleSheet("");
        }

        if (obj["elapsed_sec"].isDouble())
        {
            elapsed_label_->setText(
                QString::number(
                    obj["elapsed_sec"].toDouble(),
                    'f', 3) + " s");
        }
        else
        {
            elapsed_label_->setText("--");
        }

        smoothing_label_->setText(
            obj["smoothing"].toString("--"));

        playback_label_->setText(playback_status_);

        // Display validated planning metrics only.
        const auto steering_counts =
            (planning_status_ == "READY" &&
             status_revision_ == scenario_revision_)
            ? obj["steering_counts"].toObject()
            : QJsonObject();

        const auto count_text =
            [](const QJsonValue &value) -> QString
            {
                if (!value.isDouble())
                {
                    return QString("N/A");
                }

                const int count = value.toInt(-1);

                return count >= 0
                    ? QString::number(count)
                    : QString("N/A");
            };

        const auto threshold =
            steering_counts.value("threshold_deg");

        steering_threshold_label_->setText(
            threshold.isDouble()
            ? QString::number(
                threshold.toDouble(), 'f', 1) + " deg"
            : QString("N/A"));

        steering_baseline_label_->setText(
            count_text(
                steering_counts.value("baseline")));

        steering_optimized_label_->setText(
            count_text(
                steering_counts.value("optimized")));

        steering_active_label_->setText(
            count_text(
                steering_counts.value("active")));

        const auto reduction_value =
            steering_counts.value("reduction");

        const auto reduction_pct =
            steering_counts.value("reduction_pct");

        steering_reduction_label_->setText("N/A");
        steering_reduction_label_->setStyleSheet("");

        if (reduction_value.isDouble())
        {
            const int reduction =
                reduction_value.toInt();

            QString reduction_text =
                QString::number(reduction);

            if (reduction_pct.isDouble())
            {
                reduction_text += QString(" (%1%)")
                    .arg(reduction_pct.toDouble(), 0, 'f', 2);
            }

            steering_reduction_label_->setText(
                reduction_text);

            if (reduction > 0)
            {
                steering_reduction_label_->setStyleSheet(
                    "color:#16a34a;font-weight:bold;");
            }
            else if (reduction < 0)
            {
                steering_reduction_label_->setStyleSheet(
                    "color:#dc2626;font-weight:bold;");
            }
        }

        reason_label_->setText(
            obj["reason"].toString().isEmpty()
            ? "--"
            : obj["reason"].toString());

        QStringList available;

        for (const auto &value :
            obj["available"].toArray())
        {
            available.append(value.toString());
        }

        available_label_->setText(
            available.isEmpty()
            ? "None"
            : available.join(", "));

        status_received_ = true;
        last_status_ = Clock::now();

        if (planning_status_ == "PLANNING")
        {
            saw_planning_ = true;
        }

        if (awaiting_state_ &&
            !waiting_for_reset_ &&
            !waiting_for_mode_ &&
            (saw_planning_ ||
             planning_status_ == "PLANNING"))
        {
            awaiting_state_ = false;
        }

        update_buttons();
    }

    // ==========================================
    // 13. Update controls
    // ==========================================

    void update_buttons()
    {
        const bool editable = can_edit();

        if (!fresh())
        {
            connection_label_->setText(
                "Backend state unavailable / stale");
        }
        else if (editable)
        {
            connection_label_->setText(
                "LIVE | Scenario editable");
        }
        else
        {
            connection_label_->setText(
                "LIVE | Scenario locked");
        }

        x_->setEnabled(editable);
        y_->setEnabled(editable);
        yaw_->setEnabled(editable);

        drop_off_selector_->setEnabled(
            editable && !drop_off_zones_.isEmpty());

        if (!fresh() || !scenario_received_)
        {
            drop_off_validation_label_->setText(
                "Waiting for backend");

            drop_off_validation_label_->setStyleSheet(
                "color: #64748b;");
        }
        else if (pose_dirty_)
        {
            drop_off_validation_label_->setText(
                "Not applied");

            drop_off_validation_label_->setStyleSheet(
                "color: #d97706;");
        }
        else if (drop_off_valid_)
        {
            drop_off_validation_label_->setText(
                "VALID | " + drop_off_id_);

            drop_off_validation_label_->setStyleSheet(
                "color: #15803d; font-weight: bold;");
        }
        else
        {
            drop_off_validation_label_->setText(
                "INVALID | " + drop_off_reason_);

            drop_off_validation_label_->setStyleSheet(
                "color: #dc2626;");
        }

        const bool command_ready =
            command_pub_->get_subscription_count() > 0;

        apply_pose_->setEnabled(
            editable && command_ready && pose_dirty_);

        target_mode_->setEnabled(editable);
        obstacle_mode_->setEnabled(editable);
        sync_parking_mode();
        sync_smoothing();

        parking_mode_selector_->setEnabled(
            can_edit_parking_mode());

        smoothing_->setEnabled(
            editable &&
            parking_mode_known());

        smoothing_->setToolTip(
            parking_mode_ == "REVERSE"
            ? QString("Enable direction-aware reverse path smoothing")
            : QString("Enable forward path smoothing"));

        plan_button_->setEnabled(
            editable &&
            parking_mode_known() &&
            !pose_dirty_ &&
            drop_off_valid_ &&
            plan_client_->service_is_ready());

        reset_button_->setEnabled(
            editable &&
            reset_client_->service_is_ready());

        for (int i = 0; i < 12; ++i)
        {
            const QString id =
                QString("P%1").arg(
                    i + 1, 2, 10, QChar('0'));

            auto *button = slot_buttons_[i];

            const bool known =
                parking_ids_.contains(id);

            const bool occupied =
                occupied_.contains(id);

            const bool target = id == target_;

            QString color = "#64748b";

            if (fresh() && known)
            {
                color = target
                    ? "#2563eb"
                    : occupied
                        ? "#dc2626"
                        : "#15803d";
            }

            button->setStyleSheet(
                QString(
                    "QPushButton {"
                    "background:%1;"
                    "color:white;"
                    "border:1px solid #64748b;"
                    "border-radius:3px;"
                    "font-weight:bold;"
                    "}"
                    "QPushButton:disabled {"
                    "color:#d1d5db;"
                    "}")
                .arg(color));

            bool selectable = false;

            if (target_mode_->isChecked())
            {
                selectable = !occupied && !target;
            }
            else
            {
                selectable = !target;
            }

            button->setEnabled(
                editable &&
                command_ready &&
                known &&
                selectable);
        }
    }

    // ==========================================
    // 14. Scenario commands
    // ==========================================

    void on_slot_clicked(const QString &id)
    {
        if (!can_edit())
        {
            return;
        }

        QJsonObject command;

        command["parking_id"] = id;

        if (target_mode_->isChecked())
        {
            if (occupied_.contains(id))
            {
                return;
            }

            command["operation"] = "set_target";
        }
        else
        {
            if (id == target_)
            {
                return;
            }

            command["operation"] = "set_occupied";

            command["occupied"] =
                !occupied_.contains(id);
        }

        send_scenario_command(command);
    }

    void send_scenario_command(QJsonObject command)
    {
        if (!can_edit() ||
            command_pub_->get_subscription_count() == 0)
        {
            return;
        }

        pending_command_id_ =
            QUuid::createUuid().toString(
                QUuid::WithoutBraces);

        command["command_id"] =
            pending_command_id_;

        pending_ = true;
        pending_started_ = Clock::now();

        String message;

        message.data =
            QJsonDocument(command)
                .toJson(QJsonDocument::Compact)
                .toStdString();

        feedback_label_->setText(
            "Sending scenario command...");

        try
        {
            command_pub_->publish(message);
        }
        catch (const std::exception &e)
        {
            pending_ = false;
            pending_command_id_.clear();

            feedback_label_->setText(
                QString::fromUtf8(e.what()));
        }

        update_buttons();
    }

    // ==========================================
    // Parking mode service
    // ==========================================

    void request_parking_mode(int index)
    {
        const QString requested =
            parking_mode_selector_->itemData(
                index).toString();

        sync_parking_mode();

        if (!can_edit_parking_mode())
        {
            return;
        }

        if (requested != "FORWARD" &&
            requested != "REVERSE")
        {
            return;
        }

        if (requested == parking_mode_)
        {
            return;
        }

        pending_ = true;
        pending_started_ = Clock::now();

        requested_revision_ = scenario_revision_;
        requested_parking_mode_ = requested;

        feedback_label_->setText(
            "Changing parking mode to " + requested + "...");

        auto request =
            std::make_shared<SetBool::Request>();

        request->data = requested == "REVERSE";

        try
        {
            auto result =
                parking_mode_client_->async_send_request(
                    request,
                    [this](
                        rclcpp::Client<SetBool>::SharedFuture future)
                    {
                        pending_ = false;
                        cancel_pending_ = {};

                        try
                        {
                            const auto response = future.get();

                            feedback_label_->setText(
                                QString::fromStdString(
                                    response->message));

                            if (response->success &&
                                !parking_mode_acknowledged())
                            {
                                awaiting_state_ = true;
                                waiting_for_mode_ = true;
                                waiting_for_reset_ = false;
                                pending_started_ = Clock::now();
                            }
                        }
                        catch (const std::exception &e)
                        {
                            feedback_label_->setText(
                                QString::fromUtf8(e.what()));
                        }

                        update_buttons();
                    });

            const auto id = result.request_id;

            cancel_pending_ =
                [client = parking_mode_client_, id]()
                {
                    client->remove_pending_request(id);
                };
        }
        catch (const std::exception &e)
        {
            pending_ = false;
            cancel_pending_ = {};

            feedback_label_->setText(
                QString::fromUtf8(e.what()));
        }

        update_buttons();
    }

    // ==========================================
    // 15. Plan service
    // ==========================================

    void request_plan()
    {
        if (!can_edit() ||
            !parking_mode_known() ||
            pose_dirty_ ||
            !drop_off_valid_ ||
            !plan_client_->service_is_ready())
        {
            return;
        }

        pending_ = true;
        saw_planning_ = false;
        pending_started_ = Clock::now();

        feedback_label_->setText(
            "Sending planning request...");

        auto request =
            std::make_shared<SetBool::Request>();

        request->data = smoothing_->isChecked();

        try
        {
            auto result = plan_client_->async_send_request(
                request,
                [this](
                    rclcpp::Client<SetBool>::SharedFuture future)
                {
                    pending_ = false;
                    cancel_pending_ = {};

                    try
                    {
                        auto response = future.get();

                        feedback_label_->setText(
                            QString::fromStdString(
                                response->message));

                        if (response->success &&
                            !saw_planning_)
                        {
                            awaiting_state_ = true;
                            waiting_for_reset_ = false;
                            pending_started_ = Clock::now();
                        }
                    }
                    catch (const std::exception &e)
                    {
                        feedback_label_->setText(
                            QString::fromUtf8(e.what()));
                    }

                    update_buttons();
                });

            const auto id = result.request_id;

            cancel_pending_ =
                [client = plan_client_, id]()
                {
                    client->remove_pending_request(id);
                };
        }
        catch (const std::exception &e)
        {
            pending_ = false;
            cancel_pending_ = {};

            feedback_label_->setText(
                QString::fromUtf8(e.what()));
        }

        update_buttons();
    }

    // ==========================================
    // 16. Reset service
    // ==========================================

    void request_reset()
    {
        if (!can_edit() ||
            !reset_client_->service_is_ready())
        {
            return;
        }

        pending_ = true;
        pending_started_ = Clock::now();

        requested_revision_ = scenario_revision_;

        feedback_label_->setText(
            "Resetting scenario...");

        auto request =
            std::make_shared<Trigger::Request>();

        try
        {
            auto result = reset_client_->async_send_request(
                request,
                [this](
                    rclcpp::Client<Trigger>::SharedFuture future)
                {
                    pending_ = false;
                    cancel_pending_ = {};

                    try
                    {
                        auto response = future.get();

                        feedback_label_->setText(
                            QString::fromStdString(
                                response->message));

                        if (response->success)
                        {
                            pose_dirty_ = false;

                            if (scenario_revision_ ==
                                requested_revision_)
                            {
                                awaiting_state_ = true;
                                waiting_for_reset_ = true;
                                pending_started_ = Clock::now();
                            }
                        }
                    }
                    catch (const std::exception &e)
                    {
                        feedback_label_->setText(
                            QString::fromUtf8(e.what()));
                    }

                    update_buttons();
                });

            const auto id = result.request_id;

            cancel_pending_ =
                [client = reset_client_, id]()
                {
                    client->remove_pending_request(id);
                };
        }
        catch (const std::exception &e)
        {
            pending_ = false;
            cancel_pending_ = {};

            feedback_label_->setText(
                QString::fromUtf8(e.what()));
        }

        update_buttons();
    }

    // ==========================================
    // 17. Request timeout
    // ==========================================

    void check_timeout()
    {
        if (!pending_ && !awaiting_state_)
        {
            return;
        }

        if (Clock::now() - pending_started_ <=
            std::chrono::seconds(5))
        {
            return;
        }

        if (cancel_pending_)
        {
            cancel_pending_();
        }

        cancel_pending_ = {};

        pending_ = false;
        awaiting_state_ = false;
        waiting_for_reset_ = false;
        waiting_for_mode_ = false;

        requested_parking_mode_.clear();

        pending_command_id_.clear();

        sync_parking_mode();

        feedback_label_->setText(
            "Acknowledgement timeout. "
            "Check backend state before retrying.");
    }

    // ==========================================
    // 18. Member variables
    // ==========================================

    QComboBox *drop_off_selector_;
    QComboBox *parking_mode_selector_;

    QLabel *drop_off_validation_label_;
    QLabel *motion_policy_label_;
    QLabel *search_timeout_label_;
    QLabel *overall_timeout_label_;

    QJsonArray drop_off_zones_;

    bool drop_off_valid_ = false;

    QString drop_off_id_;
    QString drop_off_reason_;

    QDoubleSpinBox *x_;
    QDoubleSpinBox *y_;
    QDoubleSpinBox *yaw_;

    QRadioButton *target_mode_;
    QRadioButton *obstacle_mode_;

    QCheckBox *smoothing_;

    QPushButton *apply_pose_;
    QPushButton *plan_button_;
    QPushButton *reset_button_;

    std::array<QPushButton *, 12> slot_buttons_{};

    QLabel *connection_label_;
    QLabel *target_label_;
    QLabel *occupied_label_;
    QLabel *revision_label_;

    QLabel *planning_label_;
    QLabel *elapsed_label_;
    QLabel *smoothing_label_;
    QLabel *available_label_;
    QLabel *playback_label_;

    QLabel *steering_threshold_label_;
    QLabel *steering_baseline_label_;
    QLabel *steering_optimized_label_;
    QLabel *steering_reduction_label_;
    QLabel *steering_active_label_;
    QLabel *reason_label_;
    QLabel *feedback_label_;

    QTimer *timer_;

    rclcpp::Node::SharedPtr node_;

    rclcpp::Publisher<String>::SharedPtr command_pub_;

    rclcpp::Subscription<String>::SharedPtr scenario_sub_;
    rclcpp::Subscription<String>::SharedPtr status_sub_;

    rclcpp::Client<SetBool>::SharedPtr plan_client_;
    rclcpp::Client<SetBool>::SharedPtr parking_mode_client_;
    rclcpp::Client<Trigger>::SharedPtr reset_client_;

    rclcpp::executors::SingleThreadedExecutor executor_;

    QSet<QString> occupied_;
    QSet<QString> parking_ids_;

    QString target_;
    QString planning_status_;
    QString playback_status_;
    QString pending_command_id_;
    QString parking_mode_;
    QString requested_parking_mode_;

    bool parking_mode_editable_ = false;
    bool waiting_for_mode_ = false;
    bool forward_smoothing_checked_ = true;
    bool reverse_smoothing_checked_ = false;

    bool scenario_received_ = false;
    bool status_received_ = false;
    bool scenario_editable_ = false;
    bool pose_dirty_ = false;
    bool pending_ = false;
    bool awaiting_state_ = false;
    bool waiting_for_reset_ = false;
    bool saw_planning_ = false;

    int scenario_revision_ = -1;
    int status_revision_ = -1;
    int requested_revision_ = -1;

    Clock::time_point last_scenario_;
    Clock::time_point last_status_;
    Clock::time_point pending_started_;

    std::function<void()> cancel_pending_;
};

}  // namespace avp_rviz_plugins

PLUGINLIB_EXPORT_CLASS(
    avp_rviz_plugins::PlanningControlPanel,
    rviz_common::Panel)

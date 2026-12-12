// SPDX-License-Identifier: GPL-2.0-only

#include <linux/build_bug.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/jiffies.h>
#include <linux/miscdevice.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/serdev.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include "stm32_motor_uapi.h"

/*
 * STM32와 같은 프레임 모듈을 그대로 쓴다. Kbuild는 M 밖의 소스를 직접 빌드하지 못하므로
 * 이 파일에 포함해 한 모듈로 빌드한다(Yocto는 같은 폴더, 수동 빌드는 Makefile의 -I).
 */
#include "motor_proto.c"

#define STM32_MOTOR_PERIOD_MS		20
#define STM32_MOTOR_STALE_MS		200
#define STM32_MOTOR_STATUS_TIMEOUT_MS	500

static_assert(sizeof(struct stm32_motor_cmd) == 4);
static_assert(sizeof(struct stm32_motor_state) == 8);

struct stm32_motor {
	struct serdev_device *serdev;
	struct miscdevice misc;
	struct delayed_work work;

	/*
	 * 프레임 결정부터 송신까지를 묶는다. 없으면 work가 정한 옛 DRIVE가 release의 STOP 뒤에 나갈 수 있다.
	 * 순서는 tx_lock → lock. receive_buf는 lock만 잡는다.
	 */
	struct mutex tx_lock;
	unsigned int tx_errors;		/* 송신 링에 프레임 전체를 못 넣은 횟수(tx_lock이 보호) */

	/* 아래 필드를 보호한다. receive_buf·work·파일 연산이 모두 프로세스 문맥이라 mutex를 쓴다. */
	struct mutex lock;
	struct mp_parser parser;
	u8 seq;
	bool opened;
	bool written;			/* open 뒤 write가 한 번이라도 있었음 */
	s16 left;
	s16 right;
	unsigned long last_write;	/* jiffies */
	bool stale;
	bool stm32_ready;		/* 마지막 STATUS의 READY 플래그 */
	unsigned long last_status;	/* jiffies */
	bool ready_lost;		/* STM32 READY 상실 또는 Pi 명령 끊김. read가 가져갈 때까지 STOP 고정 */
	struct mp_status status;
};

/*
 * tx_lock을 잡고, 상태 lock 밖에서 부른다. serdev_device_write_buf는 블로킹하지 않는다.
 * 링이 차서 덜 써지면(음수 오류 포함) 나머지는 버리고 tx_errors를 센다. 앞부분만 나간 프레임은 STM32가 CRC 오류로 버린다.
 */
static void stm32_motor_send(struct stm32_motor *motor, const struct mp_frame *frame)
{
	u8 buf[MP_FRAME_MAX];
	size_t len;
	int ret;

	len = mp_encode(frame, buf, sizeof(buf));
	if (!len)
		return;

	ret = serdev_device_write_buf(motor->serdev, buf, len);
	if (ret == (int)len)
		return;

	/* ratelimit에 걸리면 매크로 인자가 평가되지 않으므로 증가는 밖에서 한다. */
	motor->tx_errors++;
	dev_warn_ratelimited(&motor->serdev->dev, "tx short %d/%zu bytes, frame dropped (tx_errors=%u)\n",
			     ret, len, motor->tx_errors);
}

static bool stm32_motor_ready(const struct stm32_motor *motor)
{
	return motor->stm32_ready &&
	       time_before(jiffies, motor->last_status + msecs_to_jiffies(STM32_MOTOR_STATUS_TIMEOUT_MS));
}

/*
 * lock을 잡고 부른다. 열려 있고 write가 있었던 명령이 200ms 넘게 끊기는 순간에만 ready_lost를 세운다.
 * 닫힌 상태와 open 뒤 첫 write 전은 끊김으로 보지 않는다.
 */
static void stm32_motor_update_stale(struct stm32_motor *motor)
{
	bool stale = motor->opened && motor->written &&
		     time_after(jiffies, motor->last_write + msecs_to_jiffies(STM32_MOTOR_STALE_MS));

	if (stale == motor->stale)
		return;

	dev_info(&motor->serdev->dev, stale ? "no drive update for >200ms; sending STOP\n" :
		 "drive updates resumed\n");
	/* 재개 뒤 옛 명령으로 다시 움직이지 않게 한다. read가 표시를 지우며 명령을 0으로 만든다. */
	if (stale)
		motor->ready_lost = true;
	motor->stale = stale;
}

/* lock을 잡고 부른다. DRIVE 대신 STOP을 보내야 하면 true. */
static bool stm32_motor_hold_stop(const struct stm32_motor *motor)
{
	return !motor->opened || !motor->written || motor->stale || motor->ready_lost;
}

/* 20ms마다 PING·STOP·DRIVE 중 하나를 보낸다. 사용자 공간 스케줄링과 무관하게 keepalive가 유지된다. */
static void stm32_motor_work(struct work_struct *work)
{
	struct stm32_motor *motor = container_of(to_delayed_work(work), struct stm32_motor, work);
	struct mp_frame frame;

	mutex_lock(&motor->tx_lock);
	mutex_lock(&motor->lock);
	stm32_motor_update_stale(motor);
	/* STM32가 막 켜졌거나 IWDG·무명령 정지로 READY를 내리면 PING부터 다시 보낸다. */
	if (!motor->stm32_ready)
		mp_make_empty(&frame, MP_TYPE_PING, motor->seq++);
	else if (stm32_motor_hold_stop(motor))
		mp_make_empty(&frame, MP_TYPE_STOP, motor->seq++);
	else
		mp_make_drive(&frame, motor->seq++, motor->left, motor->right);
	mutex_unlock(&motor->lock);

	stm32_motor_send(motor, &frame);
	mutex_unlock(&motor->tx_lock);

	schedule_delayed_work(&motor->work, msecs_to_jiffies(STM32_MOTOR_PERIOD_MS));
}

/* lock을 잡고 부른다. */
static void stm32_motor_handle_status(struct stm32_motor *motor, const struct mp_status *status)
{
	bool ready = status->flags & MP_STATUS_READY;

	if (ready != motor->stm32_ready)
		dev_info(&motor->serdev->dev, "link %s (flags 0x%02x)\n", ready ? "ready" : "lost READY",
			 status->flags);

	/* 사용자 공간이 read로 가져갈 때까지 STOP만 보낸다. 상실 구간이 짧아도 놓치지 않게 사건으로 남긴다(open이 지운다). */
	if (motor->stm32_ready && !ready)
		motor->ready_lost = true;

	motor->stm32_ready = ready;
	motor->status = *status;
	motor->last_status = jiffies;
}

static int stm32_motor_receive_buf(struct serdev_device *serdev, const unsigned char *data, size_t count)
{
	struct stm32_motor *motor = serdev_device_get_drvdata(serdev);
	struct mp_status status;
	size_t i;

	mutex_lock(&motor->lock);
	for (i = 0; i < count; i++) {
		if (mp_parser_feed(&motor->parser, data[i]) != MP_FEED_FRAME)
			continue;

		if (mp_read_status(&motor->parser.frame, &status) == 0)
			stm32_motor_handle_status(motor, &status);
	}
	mutex_unlock(&motor->lock);

	return count;
}

static const struct serdev_device_ops stm32_motor_serdev_ops = {
	.receive_buf = stm32_motor_receive_buf,
};

static int stm32_motor_open(struct inode *inode, struct file *file)
{
	struct stm32_motor *motor = container_of(file->private_data, struct stm32_motor, misc);

	mutex_lock(&motor->lock);
	if (motor->opened) {
		mutex_unlock(&motor->lock);
		return -EBUSY;
	}
	motor->opened = true;
	motor->written = false;
	motor->left = 0;
	motor->right = 0;
	motor->last_write = jiffies;
	motor->stale = false;
	motor->ready_lost = false;
	mutex_unlock(&motor->lock);

	file->private_data = motor;
	return nonseekable_open(inode, file);
}

/* 프로세스가 죽어도 불린다. keepalive 시간 초과를 기다리지 않고 바로 STOP을 보낸다. */
static int stm32_motor_release(struct inode *inode, struct file *file)
{
	struct stm32_motor *motor = file->private_data;
	struct mp_frame frame;

	/* work가 먼저면 그 프레임 뒤에, 나중이면 opened=false를 보고 STOP을 만들므로 마지막 프레임은 항상 STOP이다. */
	mutex_lock(&motor->tx_lock);
	mutex_lock(&motor->lock);
	motor->opened = false;
	motor->written = false;
	motor->left = 0;
	motor->right = 0;
	motor->stale = false;
	mp_make_empty(&frame, MP_TYPE_STOP, motor->seq++);
	mutex_unlock(&motor->lock);

	stm32_motor_send(motor, &frame);
	mutex_unlock(&motor->tx_lock);
	return 0;
}

static ssize_t stm32_motor_read(struct file *file, char __user *buf, size_t count, loff_t *ppos)
{
	struct stm32_motor *motor = file->private_data;
	struct stm32_motor_state state = {};

	if (count < sizeof(state))
		return -EINVAL;

	mutex_lock(&motor->lock);
	state.flags = motor->status.flags;
	state.rx_errors = motor->status.rx_errors;
	state.ready = stm32_motor_ready(motor);
	state.ready_lost = motor->ready_lost;
	state.left = motor->status.left;
	state.right = motor->status.right;
	/* 상실·끊김을 넘겨주면서 명령을 0으로 만든다. 표시를 지운 뒤 옛 명령이 한 번 나가는 틈을 막는다. */
	if (motor->ready_lost) {
		motor->left = 0;
		motor->right = 0;
		motor->ready_lost = false;
	}
	mutex_unlock(&motor->lock);

	if (copy_to_user(buf, &state, sizeof(state)))
		return -EFAULT;
	return sizeof(state);
}

static ssize_t stm32_motor_write(struct file *file, const char __user *buf, size_t count, loff_t *ppos)
{
	struct stm32_motor *motor = file->private_data;
	struct stm32_motor_cmd cmd;

	if (count != sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(&cmd, buf, sizeof(cmd)))
		return -EFAULT;

	mutex_lock(&motor->lock);
	motor->left = clamp_t(s16, cmd.left, -MP_DRIVE_MAX, MP_DRIVE_MAX);
	motor->right = clamp_t(s16, cmd.right, -MP_DRIVE_MAX, MP_DRIVE_MAX);
	motor->last_write = jiffies;
	motor->written = true;
	mutex_unlock(&motor->lock);

	return count;
}

static const struct file_operations stm32_motor_fops = {
	.owner = THIS_MODULE,
	.open = stm32_motor_open,
	.release = stm32_motor_release,
	.read = stm32_motor_read,
	.write = stm32_motor_write,
	.llseek = no_llseek,
};

static int stm32_motor_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct stm32_motor *motor;
	unsigned int actual;
	u32 speed;
	int ret;

	ret = of_property_read_u32(dev->of_node, "current-speed", &speed);
	if (ret)
		return dev_err_probe(dev, ret, "missing current-speed\n");

	motor = devm_kzalloc(dev, sizeof(*motor), GFP_KERNEL);
	if (!motor)
		return -ENOMEM;

	motor->serdev = serdev;
	mutex_init(&motor->tx_lock);
	mutex_init(&motor->lock);
	mp_parser_reset(&motor->parser);
	INIT_DELAYED_WORK(&motor->work, stm32_motor_work);
	serdev_device_set_drvdata(serdev, motor);
	serdev_device_set_client_ops(serdev, &stm32_motor_serdev_ops);

	ret = devm_serdev_device_open(dev, serdev);
	if (ret)
		return dev_err_probe(dev, ret, "serdev open\n");

	actual = serdev_device_set_baudrate(serdev, speed);
	if (actual != speed)
		dev_warn(dev, "baud %u requested, %u set\n", speed, actual);
	serdev_device_set_flow_control(serdev, false);
	ret = serdev_device_set_parity(serdev, SERDEV_PARITY_NONE);
	if (ret)
		return dev_err_probe(dev, ret, "set parity\n");

	motor->misc.minor = MISC_DYNAMIC_MINOR;
	motor->misc.name = "stm32_motor";
	motor->misc.fops = &stm32_motor_fops;
	motor->misc.parent = dev;
	ret = misc_register(&motor->misc);
	if (ret)
		return dev_err_probe(dev, ret, "misc register\n");

	schedule_delayed_work(&motor->work, 0);
	dev_info(dev, "%u baud, /dev/%s\n", actual, motor->misc.name);
	return 0;
}

/*
 * 열린 파일이 있으면 fops.owner 참조로 rmmod가 거부되고, suppress_bind_attrs로 수동 unbind도 막혀 있다.
 * 한계: 열린 채 부모 UART가 제거되면(런타임 overlay 제거, PL011 unbind) release가 해제된 motor를 쓸 수 있다.
 * overlay는 config.txt로만 적용하므로 지원하지 않는 경로로 둔다(bsp/docs/motor.md 6장).
 */
static void stm32_motor_remove(struct serdev_device *serdev)
{
	struct stm32_motor *motor = serdev_device_get_drvdata(serdev);
	struct mp_frame frame;

	misc_deregister(&motor->misc);
	cancel_delayed_work_sync(&motor->work);

	mutex_lock(&motor->tx_lock);
	mutex_lock(&motor->lock);
	mp_make_empty(&frame, MP_TYPE_STOP, motor->seq++);
	mutex_unlock(&motor->lock);
	stm32_motor_send(motor, &frame);
	mutex_unlock(&motor->tx_lock);

	/* devm이 포트를 닫기 전에 STOP이 선로로 나가게 한다. */
	serdev_device_wait_until_sent(serdev, msecs_to_jiffies(50));
}

static const struct of_device_id stm32_motor_of_match[] = {
	{ .compatible = "veda,stm32-motor" },
	{ }
};
MODULE_DEVICE_TABLE(of, stm32_motor_of_match);

static struct serdev_device_driver stm32_motor_driver = {
	.driver = {
		.name = "stm32_motor",
		.of_match_table = stm32_motor_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = stm32_motor_probe,
	.remove = stm32_motor_remove,
};
module_serdev_device_driver(stm32_motor_driver);

MODULE_DESCRIPTION("STM32 motor link over serdev (VEDA tank)");
MODULE_LICENSE("GPL");

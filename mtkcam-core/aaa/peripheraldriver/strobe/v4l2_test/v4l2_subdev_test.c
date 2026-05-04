#include <stdio.h>
#include <stdlib.h>
#include <error.h>
#include <errno.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <string.h>

#include <linux/media.h>
#include <linux/v4l2-subdev.h>

const char *media_dev = "/dev/media0";
const char *input_dev = "/dev/v4l-subdev1";

#define TEST_LEVEL_NUM 32
#define TEST_DUAL_LEVEL_NUM 23
#define TEST_MIXED_LEVEL_NUM 28

#define TEST_INTERVAL 1
#define TIMEOUT_TEST_INTERVAL 4

#define SUBDEV_FILE_LENGTH 32

static const int test_current[TEST_LEVEL_NUM] = {
  25,   50,  75, 100, 125, 150, 175,  200,  225,  250,
  275,  300, 325, 350, 375, 400, 450,  500,  550,  600,
  650,  700, 750, 800, 850, 900, 950, 1000, 1050, 1100,
  1150, 1200
};

int queryCtrl(int fd){
  struct v4l2_queryctrl queryctrl;
  int ret;
  queryctrl.id = V4L2_CID_FLASH_INTENSITY;

  ret = ioctl (fd, VIDIOC_QUERYCTRL, &queryctrl);
  if(ret != 0)
    printf("ioctl query flash intensity ret=%d %s\n", ret, strerror(errno));

  printf("default:%d, min:%d, max:%d step:%d\n",
      queryctrl.default_value,
      queryctrl.minimum,
      queryctrl.maximum,
      queryctrl.step
      );

  queryctrl.id = V4L2_CID_FLASH_TORCH_INTENSITY;

  ret = ioctl (fd, VIDIOC_QUERYCTRL, &queryctrl);
  if(ret != 0)
    printf("ioctl query torch intensity ret=%d %s\n", ret, strerror(errno));

  printf("default:%d, min:%d, max:%d step:%d\n",
      queryctrl.default_value,
      queryctrl.minimum,
      queryctrl.maximum,
      queryctrl.step
      );

  return 0;
}

int runTorchTest(int fd, int duty, int duration){
  struct v4l2_control control;
  int ret;

  control.id = V4L2_CID_FLASH_TORCH_INTENSITY;
  control.value = duty;

  ret = ioctl(fd, VIDIOC_S_CTRL, &control);
  if(ret != 0)
    printf("ioctl FLASH_TORCH_INTENSITY ret=%d %s\n", ret, strerror(errno));

  control.id = V4L2_CID_FLASH_LED_MODE;
  control.value = V4L2_FLASH_LED_MODE_TORCH;

  ret = ioctl(fd, VIDIOC_S_CTRL, &control);
  if(ret != 0)
    printf("ioctl FLASH_LED_MODE ret=%d %s\n", ret, strerror(errno));
  sleep(duration);

  control.id = V4L2_CID_FLASH_LED_MODE;
  control.value = V4L2_FLASH_LED_MODE_NONE;

  ret = ioctl(fd, VIDIOC_S_CTRL, &control);
  if(ret != 0)
    printf("ioctl FLASH_LED_NONE ret=%d %s\n", ret, strerror(errno));

  return ret;
}

int runPreTorchSetting(int fd, int duty)
{
  struct v4l2_control control;
  int ret;

  control.id = V4L2_CID_FLASH_TORCH_INTENSITY;
  control.value = duty;

  ret = ioctl(fd, VIDIOC_S_CTRL, &control);
  if(ret != 0)
    printf("ioctl FLASH_TORCH_INTENSITY ret=%d %s\n", ret, strerror(errno));

  control.id = V4L2_CID_FLASH_LED_MODE;
  control.value = V4L2_FLASH_LED_MODE_TORCH;

  ret = ioctl(fd, VIDIOC_S_CTRL, &control);
  if(ret != 0)
    printf("ioctl FLASH_LED_MODE ret=%d %s\n", ret, strerror(errno));

  return ret;
}

int runPostTorchSetting(int fd)
{
  struct v4l2_control control;
  int ret;

  control.id = V4L2_CID_FLASH_LED_MODE;
  control.value = V4L2_FLASH_LED_MODE_NONE;

  ret = ioctl(fd, VIDIOC_S_CTRL, &control);
  if(ret != 0)
    printf("ioctl FLASH_LED_NONE ret=%d %s\n", ret, strerror(errno));

  return ret;
}

int runStrobeTest(int fd, int duty, int duration, int timeout){
  struct v4l2_control control;
  int ret;

  control.id = V4L2_CID_FLASH_INTENSITY;
  control.value = duty;

  ret = ioctl(fd, VIDIOC_S_CTRL, &control);
  if(ret != 0)
    printf("ioctl FLASH_INTENSITY ret=%d %s\n", ret, strerror(errno));

  control.id = V4L2_CID_FLASH_TIMEOUT;
  control.value = timeout;

  ret = ioctl(fd, VIDIOC_S_CTRL, &control);
  if(ret != 0)
    printf("ioctl FLASH_TIMEOUT ret=%d %s\n", ret, strerror(errno));

  control.id = V4L2_CID_FLASH_LED_MODE;
  control.value = V4L2_FLASH_LED_MODE_FLASH;

  ret = ioctl(fd, VIDIOC_S_CTRL, &control);
  if(ret != 0)
    printf("ioctl FLASH_LED_MODE ret=%d %s\n", ret, strerror(errno));

  control.id = V4L2_CID_FLASH_STROBE;

  ret = ioctl(fd, VIDIOC_S_CTRL, &control);
  if(ret != 0)
    printf("ioctl FLASH_STROBE ret=%d %s\n", ret, strerror(errno));

  sleep(duration);

  control.id = V4L2_CID_FLASH_STROBE_STOP;

  ret = ioctl(fd, VIDIOC_S_CTRL, &control);
  if(ret != 0)
    printf("ioctl FLASH_STROBE_STOP ret=%d %s\n", ret, strerror(errno));

  control.id = V4L2_CID_FLASH_LED_MODE;
  control.value = V4L2_FLASH_LED_MODE_NONE;

  ret = ioctl(fd, VIDIOC_S_CTRL, &control);
  if(ret != 0)
    printf("ioctl FLASH_LED_MODE ret=%d %s\n", ret, strerror(errno));

  return ret;
}

int runPreStrobeSetting(int fd, int duty, int timeout)
{
  struct v4l2_control control;
  int ret;

  control.id = V4L2_CID_FLASH_INTENSITY;
  control.value = duty;

  ret = ioctl(fd, VIDIOC_S_CTRL, &control);
  if(ret != 0)
    printf("ioctl FLASH_INTENSITY ret=%d %s\n", ret, strerror(errno));

  control.id = V4L2_CID_FLASH_TIMEOUT;
  control.value = timeout;

  ret = ioctl(fd, VIDIOC_S_CTRL, &control);
  if(ret != 0)
    printf("ioctl FLASH_TIMEOUT ret=%d %s\n", ret, strerror(errno));

  control.id = V4L2_CID_FLASH_LED_MODE;
  control.value = V4L2_FLASH_LED_MODE_FLASH;

  ret = ioctl(fd, VIDIOC_S_CTRL, &control);
  if(ret != 0)
    printf("ioctl FLASH_LED_MODE ret=%d %s\n", ret, strerror(errno));

  control.id = V4L2_CID_FLASH_STROBE;

  ret = ioctl(fd, VIDIOC_S_CTRL, &control);
  if(ret != 0)
    printf("ioctl FLASH_STROBE ret=%d %s\n", ret, strerror(errno));

  return 0;
}

int runPostStrobeSetting(int fd)
{
  struct v4l2_control control;
  int ret;

  control.id = V4L2_CID_FLASH_STROBE_STOP;

  ret = ioctl(fd, VIDIOC_S_CTRL, &control);
  if(ret != 0)
    printf("ioctl FLASH_STROBE_STOP ret=%d %s\n", ret, strerror(errno));

  return 0;
}

int runDualStrobeTest(int fd1, int fd2, int duty, int duration, int timeout)
{
  runPreStrobeSetting(fd1, duty, timeout);
  runPreStrobeSetting(fd2, duty, timeout);

  sleep(duration);

  runPostStrobeSetting(fd1);
  runPostStrobeSetting(fd2);

  return 0;
}

int runDualStrobeTest2(int fd1, int fd2, int duty, int duration, int timeout)
{
  runPreStrobeSetting(fd1, 500000, timeout);
  runPreStrobeSetting(fd2, duty, timeout);

  sleep(duration);

  runPostStrobeSetting(fd1);
  runPostStrobeSetting(fd2);

  return 0;
}

#if 0
int runDualStrobeTest2(int fd1, int fd2, int duty, int duration)
{
  runPreTorchSetting(fd1, 100000);
  runPreStrobeSetting(fd2, duty);

  sleep(duration);

  runPostTorchSetting(fd1);
  runPostStrobeSetting(fd2);

  sleep(duration);
  return 0;
}

int runDualStrobeTest3(int fd1, int fd2, int duty, int duration)
{
  runPreStrobeSetting(fd1, duty);
  runPreTorchSetting(fd2, 100000);

  sleep(duration);

  runPostStrobeSetting(fd1);
  runPostTorchSetting(fd2);

  return 0;
}

#endif

int getSubDevName(int major, int minor, char *subDevName)
{
  char sysname[32];
  char target[256];
  char *p;
  int ret;

  ret = sprintf(sysname, "/sys/dev/char/%u:%u", major, minor);
  if (ret < 0) {
    printf("sprintf failed error(%s).\n",
        strerror(errno));
  }

  ret = readlink(sysname, target, sizeof(target) - 1);
  if (ret < 0) {
    printf("readlink failed error(%s).\n",
        strerror(errno));
    return -1;
  }

  target[ret] = '\0';
  p = strrchr(target, '/');
  ret = snprintf(subDevName, SUBDEV_FILE_LENGTH, "%s", p + 1);
  if (ret < 0) {
    printf("snprintf failed error(%s).\n",
        strerror(errno));
  }

  printf("[%s] readlink:%s\n", __FUNCTION__, subDevName);
  return 0;
}

int getSubDevice(char *driverName)
{
  struct media_device_info mdev_info;

  char devName[32];

  int num_media_devices = 0;
  int dev_fd = -1, rc = -1, ret = -1;

  while (1)
  {
    int num_entities = 0;

    ret = snprintf(devName, sizeof(devName), "/dev/media%d", num_media_devices);
    if (ret < 0) {
      printf("snprintf failed error(%s).\n",
          strerror(errno));
    }

    dev_fd = open(devName, O_RDWR | O_NONBLOCK);
    printf("open /dev/media%d : %d , %s\n", num_media_devices, dev_fd, strerror(errno));

    if (dev_fd < 0) {
      printf("Done enumerating media devices 1 \n");
      return -1;
    }

    num_media_devices++;

    rc = ioctl(dev_fd, MEDIA_IOC_DEVICE_INFO, &mdev_info);

    if (rc < 0) {
      printf("get MEDIA_IOC_DEVICE_INFO failed\n");
    }

    printf("get mdev_info.driver   : %s\n", mdev_info.driver);
    printf("get mdev_info.model    : %s\n", mdev_info.model);
    printf("get mdev_info.serial   : %s\n", mdev_info.serial);
    printf("get mdev_info.bus_info : %s\n", mdev_info.bus_info);

    while (1)
    {
      struct media_entity_desc entity;
      char v4l_subdev_name[SUBDEV_FILE_LENGTH] = {0};
      char subdev_name[SUBDEV_FILE_LENGTH] = {0};

      memset(&entity, 0, sizeof(entity));
      entity.id = num_entities | MEDIA_ENT_ID_FLAG_NEXT;
      num_entities++;
      ret = ioctl(dev_fd, MEDIA_IOC_ENUM_ENTITIES, &entity);
      if (ret < 0) {
        printf("Done enumerating media entities\n");
        break;
      }

      // printf("entity name %s, type 0x%x, group id %d, major %d minor %d\n", entity.name, entity.type, entity.group_id, entity.dev.major, entity.dev.minor);

      if (entity.type == MEDIA_ENT_T_V4L2_SUBDEV_FLASH)
      {
        printf("driver name:%s entity name:%s\n", driverName, entity.name);
        if (strncmp(driverName, entity.name, strlen(driverName))==0)
        {
          int sd_fd;

          getSubDevName(entity.dev.major, entity.dev.minor, v4l_subdev_name);
          printf("getSubDevName:%s\n", v4l_subdev_name);

          ret = snprintf(subdev_name, sizeof(subdev_name), "/dev/%s", v4l_subdev_name);
          if (ret < 0) {
            printf("snprintf failed error(%s).\n",
                strerror(errno));
          }
          sd_fd = open(subdev_name, O_RDWR);
          printf("Open subdev: %d\n", sd_fd);
          if (sd_fd >= 0) {
            close(dev_fd);
            return sd_fd;
          }
        }
      }
    }

    //close FD before next run
    if (dev_fd >= 0)
    {
      close(dev_fd);
    }
  }

  return -1;
}

int main(int argc, char *argv[]){
  printf("v4l2 test start!\n");
  int opt;
  int current;

  int fd1 = getSubDevice("lm3643-led0");
  int fd2 = getSubDevice("lm3643-led1");
  while ((opt = getopt(argc, argv, "hlHLdDqi:mr")) != -1){
    switch (opt) {
      case 'h':
        for(int i=0; i<TEST_LEVEL_NUM; i++){
          printf("current:%d\n", test_current[i] * 1000);
          runStrobeTest(fd1, test_current[i] * 1000, TEST_INTERVAL, 4000);
          sleep(1);
        }
        break;
      case 'l':
        for(int i=0; i<TEST_LEVEL_NUM; i++){
          printf("current:%d\n", test_current[i] * 1000);
          runStrobeTest(fd2, test_current[i] * 1000, TEST_INTERVAL, 4000);
          sleep(1);
        }
        break;
      case 'H':
        for(int i=0; i<TEST_LEVEL_NUM; i++){
          printf("current:%d\n", test_current[i] * 1000);
          runStrobeTest(fd1, test_current[i] * 1000, TIMEOUT_TEST_INTERVAL, 400000);
          sleep(1);
        }
        break;
      case 'L':
        for(int i=0; i<TEST_LEVEL_NUM; i++){
          printf("current:%d\n", test_current[i] * 1000);
          runStrobeTest(fd2, test_current[i] * 1000, TIMEOUT_TEST_INTERVAL, 400000);
          sleep(1);
        }
        break;

      case 'd':
        for(int i=0; i<TEST_DUAL_LEVEL_NUM; i++){
          printf("current:%d\n", test_current[i] * 1000);
          runDualStrobeTest(fd1, fd2, test_current[i] * 1000, TEST_INTERVAL, 4000);
        }
        break;
      case 'D':
        for(int i=0; i<TEST_DUAL_LEVEL_NUM; i++){
          printf("current:%d\n", test_current[i] * 1000);
          runDualStrobeTest(fd1, fd2, test_current[i] * 1000, TIMEOUT_TEST_INTERVAL, 400000);
        }
        break;
      case 'i':
        current = atoi(optarg);
        printf("current:%d\n", current);
        runStrobeTest(fd1, current, TEST_INTERVAL, 4000);
        sleep(5);
        break;

      case 'm':
        for(int i=0; i<TEST_DUAL_LEVEL_NUM; i++){
          printf("current:%d\n", test_current[i] * 1000);
          runDualStrobeTest2(fd1, fd2, test_current[i] * 1000, TEST_INTERVAL, 400000);
        }
        break;
      case 'r':
        for(int i=0; i<TEST_DUAL_LEVEL_NUM; i++){
          printf("current:%d\n", test_current[i] * 1000);
          runDualStrobeTest(fd2, fd1, test_current[i] * 1000, TEST_INTERVAL, 4000);
        }
        break;
#if 0
      case 'M':
        for(int i=0; i<TEST_DUAL_LEVEL_NUM; i++){
          printf("current:%d\n", test_current[i] * 1000);
          runDualStrobeTest3(fd1, fd2, test_current[i] * 1000, 1);
        }
#endif
        break;
      case 'q':
        queryCtrl(fd1);
        break;
      default:
        printf("Invalid argument!\n");
    }
  }
  close(fd1);
  close(fd2);

  return 0;
}

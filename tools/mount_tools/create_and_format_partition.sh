#!/bin/bash

set -e

DISK="/dev/nvme0n1"
PARTITION="${DISK}p1"
MOUNT_DIR="/media/data"
FSTAB_BACKUP="/etc/fstab.backup"

if [[ $EUID -ne 0 ]]; then
  echo "❌ 请使用 sudo 运行此脚本"
  exit 1
fi

echo ">> 1. 备份 fstab 到 $FSTAB_BACKUP"
cp /etc/fstab "$FSTAB_BACKUP"

# 检查目标分区是否已存在
if lsblk -no NAME "${PARTITION}" &>/dev/null; then
  echo "✅ 检测到目标分区 $PARTITION 已存在，跳过分区和格式化步骤"
else

  echo ">> 2. 清空原有分区信息"
  wipefs -a "$DISK"
  sleep 1

  echo ">> 3. 创建 GPT 分区表并新建 ext4 分区"
  parted -s "$DISK" mklabel gpt
  parted -s "$DISK" mkpart primary ext4 0% 100%
  sleep 2

  echo ">> 4. 格式化为 ext4"
  mkfs.ext4 "$PARTITION"
fi

echo ">> 5. 获取 UUID"
UUID=$(blkid -s UUID -o value "$PARTITION")
if [ -z "$UUID" ]; then
  echo "❌ 无法获取 UUID"
  exit 1
fi

echo ">> 6. 创建挂载点 $MOUNT_DIR"
mkdir -p "$MOUNT_DIR"

echo ">> 7. 写入 /etc/fstab"
# 使用nofail选项，确保即使挂载失败系统也能正常启动
FSTAB_ENTRY="UUID=$UUID  $MOUNT_DIR  ext4  defaults,nofail  0  2"
if grep -q "$UUID" /etc/fstab; then
  echo "⚠️ fstab 中已存在该 UUID，跳过写入"
else
  echo "$FSTAB_ENTRY" >> /etc/fstab
  echo "✅ fstab 写入完成: $FSTAB_ENTRY"
fi

echo ">> 8. 执行挂载"
mount -a

echo "✅ 全部完成！现在你可以重启验证是否自动挂载了。"


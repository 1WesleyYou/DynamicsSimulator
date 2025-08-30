# 使用 Ubuntu 22.04 作为基础镜像
FROM ubuntu:22.04

# 更新软件包列表并安装 vim 和 cargo
RUN apt-get update && apt-get install -y vim cargo

# 设置工作目录
WORKDIR /app

# 将当前目录下的文件复制到容器的工作目录中
COPY . /app

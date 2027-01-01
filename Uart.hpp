#pragma once

class Uart
{
private:
    int fd_=-1;
public:
    Uart()=default;
    ~Uart();

    Uart(const Uart&)=delete;
    Uart& operator=(const Uart&)=delete;

    bool open(const char *device_path, int baudrate=115200,int datebits=8, char paritybits='N', int stopbits=1);

    int  write(const void* data, int len);
    int  write(const char* s);
    bool is_open() const { return fd_ >= 0;}

    void close();
};

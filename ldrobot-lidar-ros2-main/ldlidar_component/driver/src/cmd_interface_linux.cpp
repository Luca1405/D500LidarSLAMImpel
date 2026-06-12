/**
 * @file         cmd_interface_linux.cpp
 * @brief        Serial Interface - Cross-Platform Version
 **/

#include "cmd_interface_linux.hpp"

#include <string.h>
#include <iostream>

#ifdef _WIN32
    #include <windows.h>
#else
    #include <sys/file.h>
    #include <unistd.h>
    #include <fcntl.h>
    #include <errno.h>
    #include <termios.h>
    #include <dirent.h>
#endif

#define MAX_ACK_BUF_LEN 4096

CmdInterfaceLinux::CmdInterfaceLinux()
    : mRxThread(nullptr)
    , mRxCount(0)
    , mReadCallback(nullptr)
#ifdef _WIN32
    , mComHandle(INVALID_HANDLE_VALUE)
#else
    , mComHandle(-1)
#endif
{
}

CmdInterfaceLinux::~CmdInterfaceLinux()
{
    Close();
}

#ifdef _WIN32
// ==================== WINDOWS VERSION ====================

bool CmdInterfaceLinux::Open(std::string& port_name)
{
    // Windows braucht Format "\\.\COM3" für COM-Ports > 9
    std::string full_port = port_name;
    if (port_name.find("\\\\.\\") == std::string::npos) {
        full_port = "\\\\.\\" + port_name;
    }

    mComHandle = CreateFileA(
        full_port.c_str(),
        GENERIC_READ | GENERIC_WRITE,
        0,
        NULL,
        OPEN_EXISTING,
        0,
        NULL
    );

    if (mComHandle == INVALID_HANDLE_VALUE) {
        std::cout << "CmdInterfaceLinux::Open open error!" << std::endl;
        return false;
    }

    DCB dcbSerialParams = {0};
    dcbSerialParams.DCBlength = sizeof(dcbSerialParams);

    if (!GetCommState(mComHandle, &dcbSerialParams)) {
        Close();
        return false;
    }

    dcbSerialParams.BaudRate = 230400;
    dcbSerialParams.ByteSize = 8;
    dcbSerialParams.StopBits = ONESTOPBIT;
    dcbSerialParams.Parity = NOPARITY;
    dcbSerialParams.fRtsControl = RTS_CONTROL_ENABLE;

    if (!SetCommState(mComHandle, &dcbSerialParams)) {
        Close();
        return false;
    }

    COMMTIMEOUTS timeouts = {0};
    timeouts.ReadIntervalTimeout = 50;
    timeouts.ReadTotalTimeoutConstant = 100;
    timeouts.ReadTotalTimeoutMultiplier = 10;
    SetCommTimeouts(mComHandle, &timeouts);

    mRxThreadExitFlag = false;
    mRxThread = new std::thread(mRxThreadProc, this);
    mIsCmdOpened = true;

    return true;
}

bool CmdInterfaceLinux::Close()
{
    if (!mIsCmdOpened)
        return true;

    mRxThreadExitFlag = true;

    if (mComHandle != INVALID_HANDLE_VALUE) {
        CloseHandle(mComHandle);
        mComHandle = INVALID_HANDLE_VALUE;
    }

    if (mRxThread && mRxThread->joinable()) {
        mRxThread->join();
        delete mRxThread;
        mRxThread = nullptr;
    }

    mIsCmdOpened = false;
    return true;
}

bool CmdInterfaceLinux::GetCmdDevices(std::vector<std::pair<std::string, std::string>>& device_list)
{
    device_list.clear();

    for (int i = 1; i <= 256; i++) {
        std::string port_name = "COM" + std::to_string(i);
        std::string full_path = "\\\\.\\" + port_name;

        HANDLE hPort = CreateFileA(full_path.c_str(), GENERIC_READ | GENERIC_WRITE,
                                   0, NULL, OPEN_EXISTING, 0, NULL);
        if (hPort != INVALID_HANDLE_VALUE) {
            CloseHandle(hPort);
            device_list.push_back({port_name, port_name});
        }
    }

    return !device_list.empty();
}

bool CmdInterfaceLinux::ReadFromIO(uint8_t* rx_buf, uint32_t rx_buf_len, uint32_t* rx_len)
{
    if (!IsOpened())
        return false;

    DWORD bytesRead = 0;
    if (ReadFile(mComHandle, rx_buf, rx_buf_len, &bytesRead, NULL)) {
        if (rx_len)
            *rx_len = bytesRead;
        return bytesRead > 0;
    }
    return false;
}

bool CmdInterfaceLinux::WriteToIo(const uint8_t* tx_buf, uint32_t tx_buf_len, uint32_t* tx_len)
{
    if (!IsOpened())
        return false;

    DWORD bytesWritten = 0;
    if (WriteFile(mComHandle, tx_buf, tx_buf_len, &bytesWritten, NULL)) {
        if (tx_len)
            *tx_len = bytesWritten;
        return true;
    }
    return false;
}

#else
// ==================== LINUX VERSION ====================

bool CmdInterfaceLinux::Open(std::string& port_name)
{
    int flags = (O_RDWR | O_NOCTTY | O_NONBLOCK);

    mComHandle = open(port_name.c_str(), flags);
    if (-1 == mComHandle) {
        std::cout << "CmdInterfaceLinux::Open open error!" << std::endl;
        return false;
    }

    struct termios options;
    if (-1 == tcgetattr(mComHandle, &options)) {
        Close();
        return false;
    }

    options.c_cflag |= (tcflag_t)(CLOCAL | CREAD | CS8 | CRTSCTS);
    options.c_cflag &= (tcflag_t) ~(CSTOPB | PARENB | PARODD);
    options.c_lflag &= (tcflag_t) ~(ICANON | ECHO | ECHOE | ECHOK | ECHONL | ISIG | IEXTEN);
    options.c_oflag &= (tcflag_t) ~(OPOST);
    options.c_iflag &= (tcflag_t) ~(IXON | IXOFF | INLCR | IGNCR | ICRNL | IGNBRK);
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = 0;
    cfsetispeed(&options, B230400);

    if (tcsetattr(mComHandle, TCSANOW, &options) < 0) {
        Close();
        return false;
    }

    tcflush(mComHandle, TCIFLUSH);

    mRxThreadExitFlag = false;
    mRxThread = new std::thread(mRxThreadProc, this);
    mIsCmdOpened = true;

    return true;
}

bool CmdInterfaceLinux::Close()
{
    if (!mIsCmdOpened)
        return true;

    mRxThreadExitFlag = true;

    if (mComHandle != -1) {
        close(mComHandle);
        mComHandle = -1;
    }

    if (mRxThread && mRxThread->joinable()) {
        mRxThread->join();
        delete mRxThread;
        mRxThread = nullptr;
    }

    mIsCmdOpened = false;
    return true;
}

bool CmdInterfaceLinux::GetCmdDevices(std::vector<std::pair<std::string, std::string>>& device_list)
{
    device_list.clear();
    DIR* dir = opendir("/dev");
    if (!dir) return false;

    struct dirent* entry;
    while ((entry = readdir(dir)) != nullptr) {
        std::string name = entry->d_name;
        if (name.find("ttyUSB") != std::string::npos ||
            name.find("ttyACM") != std::string::npos) {
            device_list.push_back({"/dev/" + name, name});
        }
    }
    closedir(dir);
    return !device_list.empty();
}

bool CmdInterfaceLinux::ReadFromIO(uint8_t* rx_buf, uint32_t rx_buf_len, uint32_t* rx_len)
{
    static timespec timeout = {0, (long)(100 * 1e6)};
    if (!IsOpened()) return false;

    fd_set read_fds;
    FD_ZERO(&read_fds);
    FD_SET(mComHandle, &read_fds);

    int r = pselect(mComHandle + 1, &read_fds, NULL, NULL, &timeout, NULL);
    if (r <= 0) return false;

    if (FD_ISSET(mComHandle, &read_fds)) {
        int32_t len = read(mComHandle, rx_buf, rx_buf_len);
        if (len > 0 && rx_len) *rx_len = len;
        return len > 0;
    }
    return false;
}

bool CmdInterfaceLinux::WriteToIo(const uint8_t* tx_buf, uint32_t tx_buf_len, uint32_t* tx_len)
{
    if (!IsOpened()) return false;
    int32_t len = write(mComHandle, tx_buf, tx_buf_len);
    if (len > 0 && tx_len) *tx_len = len;
    return len > 0;
}

#endif

// ==================== GEMEINSAMER CODE ====================

void CmdInterfaceLinux::mRxThreadProc(void* param)
{
    CmdInterfaceLinux* cmd_if = (CmdInterfaceLinux*)param;
    char* rx_buf = new char[MAX_ACK_BUF_LEN + 1];

    while (!cmd_if->mRxThreadExitFlag.load()) {
        uint32_t readed = 0;
        bool res = cmd_if->ReadFromIO((uint8_t*)rx_buf, MAX_ACK_BUF_LEN, &readed);
        if (res && readed) {
            cmd_if->mRxCount += readed;
            if (cmd_if->mReadCallback != nullptr) {
                cmd_if->mReadCallback(rx_buf, readed);
            }
        }
    }

    delete[] rx_buf;
}
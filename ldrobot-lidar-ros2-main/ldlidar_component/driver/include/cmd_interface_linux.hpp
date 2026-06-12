#ifndef __CMD_INTERFACE_LINUX_H__
#define __CMD_INTERFACE_LINUX_H__

#include <string>
#include <vector>
#include <thread>
#include <atomic>
#include <functional>
#include <cstdint>

#ifdef _WIN32
    #include <windows.h>
#endif

class CmdInterfaceLinux
{
public:
    CmdInterfaceLinux();
    ~CmdInterfaceLinux();

    bool Open(std::string& port_name);
    bool Close();
    bool IsOpened() { return mIsCmdOpened; }
    
    bool ReadFromIO(uint8_t* rx_buf, uint32_t rx_buf_len, uint32_t* rx_len);
    bool WriteToIo(const uint8_t* tx_buf, uint32_t tx_buf_len, uint32_t* tx_len);
    
    bool GetCmdDevices(std::vector<std::pair<std::string, std::string>>& device_list);
    
    void SetReadCallback(std::function<void(const char*, size_t)> callback) {
        mReadCallback = callback;
    }

private:
    static void mRxThreadProc(void* param);
    
    std::thread* mRxThread;
    std::atomic<bool> mRxThreadExitFlag{false};
    std::atomic<bool> mIsCmdOpened{false};
    long mRxCount;
    std::function<void(const char*, size_t)> mReadCallback;
    
#ifdef _WIN32
    HANDLE mComHandle;
#else
    int mComHandle;
#endif
};

#endif
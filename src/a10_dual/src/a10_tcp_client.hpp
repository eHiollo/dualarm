#ifndef A10_TCP_CLIENT_HPP_
#define A10_TCP_CLIENT_HPP_

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// Thread-safe TCP client for A10 robot, compatible with the provided Python A10MockServer.
// Protocol: Line-delimited JSON.
// Commands:
//   GET_STATE -> returns {"q": [7 floats]}
//   SET_JOINTS {"q": [7 floats]} -> updates server state
class A10TcpClient
{
public:
    A10TcpClient();
    ~A10TcpClient();

    bool start(const std::string &host, uint16_t port);
    void stop();

    bool send_get_state();
    bool send_set_joints(const std::vector<double> &q);

    // Get latest joint state copy (7 joints)
    std::vector<double> get_latest_q();

private:
    bool send_line(const std::string &line);
    void readerLoop();
    void process_line(const std::string &line);

    int sockfd_;
    std::atomic<bool> running_;
    std::thread reader_thread_;
    std::mutex q_mutex_;
    std::vector<double> q_;
};

#endif // A10_TCP_CLIENT_HPP_

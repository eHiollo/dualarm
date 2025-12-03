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

// Simple thread-safe TCP client that speaks a small line-delimited JSON protocol
// compatible with the Python mock server in the repo. It connects to a host:port,
// sends text commands (GET_STATE / SET_JOINTS <json>), and parses responses like {"q": [..]}\n
class X7TcpClient
{
public:
    X7TcpClient()
      : sockfd_(-1), running_(false)
    {}

    ~X7TcpClient()
    {
        stop();
    }

    bool start(const std::string &host, uint16_t port)
    {
        stop();

        sockfd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        if (sockfd_ < 0)
        {
            perror("socket");
            return false;
        }

        struct sockaddr_in serv_addr;
        std::memset(&serv_addr, 0, sizeof(serv_addr));
        serv_addr.sin_family = AF_INET;
        serv_addr.sin_port = htons(port);

        if (::inet_pton(AF_INET, host.c_str(), &serv_addr.sin_addr) <= 0)
        {
            std::cerr << "Invalid host: " << host << std::endl;
            ::close(sockfd_);
            sockfd_ = -1;
            return false;
        }

        if (::connect(sockfd_, (struct sockaddr *)&serv_addr, sizeof(serv_addr)) < 0)
        {
            perror("connect");
            ::close(sockfd_);
            sockfd_ = -1;
            return false;
        }

        running_.store(true);
        reader_thread_ = std::thread(&X7TcpClient::readerLoop, this);
        return true;
    }

    void stop()
    {
        if (!running_.load())
            return;

        running_.store(false);
        if (sockfd_ >= 0)
        {
            ::shutdown(sockfd_, SHUT_RDWR);
            ::close(sockfd_);
            sockfd_ = -1;
        }

        if (reader_thread_.joinable())
            reader_thread_.join();
    }

    bool send_get_state()
    {
        return send_line("GET_STATE\n");
    }

    bool send_set_joints(const std::vector<double> &q)
    {
        std::string payload = "{\"q\": [";
        for (size_t i = 0; i < q.size(); ++i)
        {
            if (i) payload += ", ";
            payload += std::to_string(q[i]);
        }
        payload += "]}\n";
        std::string cmd = std::string("SET_JOINTS ") + payload;
        return send_line(cmd);
    }

    // Get latest joint state copy
    std::vector<double> get_latest_q()
    {
        std::lock_guard<std::mutex> lk(q_mutex_);
        return q_;
    }

private:
    bool send_line(const std::string &line)
    {
        if (sockfd_ < 0)
            return false;

        ssize_t total = 0;
        const char *buf = line.c_str();
        size_t left = line.size();
        while (left > 0)
        {
            ssize_t n = ::send(sockfd_, buf + total, left, 0);
            if (n <= 0)
            {
                perror("send");
                return false;
            }
            total += n;
            left -= n;
        }
        return true;
    }

    void readerLoop()
    {
        std::string buffer;
        buffer.reserve(1024);

        while (running_.load())
        {
            char tmp[1024];
            ssize_t n = ::recv(sockfd_, tmp, sizeof(tmp), 0);
            if (n > 0)
            {
                buffer.append(tmp, tmp + n);
                // process complete lines
                size_t pos;
                while ((pos = buffer.find('\n')) != std::string::npos)
                {
                    std::string line = buffer.substr(0, pos);
                    buffer.erase(0, pos + 1);
                    process_line(line);
                }
            }
            else if (n == 0)
            {
                // connection closed
                std::cerr << "Connection closed by remote" << std::endl;
                running_.store(false);
                break;
            }
            else
            {
                // recv error
                if (errno == EINTR)
                    continue;
                perror("recv");
                running_.store(false);
                break;
            }
        }
    }

    void process_line(const std::string &line)
    {
        // Very small JSON parse: look for "q": [ ... ] and parse numbers
        size_t qpos = line.find("\"q\"");
        if (qpos == std::string::npos)
            return;
        size_t lbr = line.find('[', qpos);
        size_t rbr = line.find(']', lbr == std::string::npos ? 0 : lbr);
        if (lbr == std::string::npos || rbr == std::string::npos || rbr <= lbr)
            return;

        std::string arr = line.substr(lbr + 1, rbr - lbr - 1);
        std::vector<double> parsed;
        size_t idx = 0;
        while (idx < arr.size())
        {
            // skip whitespace
            while (idx < arr.size() && isspace((unsigned char)arr[idx])) ++idx;
            if (idx >= arr.size()) break;
            // find next comma
            size_t comma = arr.find(',', idx);
            std::string token;
            if (comma == std::string::npos)
            {
                token = arr.substr(idx);
                idx = arr.size();
            }
            else
            {
                token = arr.substr(idx, comma - idx);
                idx = comma + 1;
            }
            // trim
            size_t b = 0, e = token.size();
            while (b < e && isspace((unsigned char)token[b])) ++b;
            while (e > b && isspace((unsigned char)token[e-1])) --e;
            if (e <= b) continue;
            std::string numstr = token.substr(b, e-b);
            try
            {
                double v = std::stod(numstr);
                parsed.push_back(v);
            }
            catch (...) { /* ignore parse errors */ }
        }

        if (!parsed.empty())
        {
            std::lock_guard<std::mutex> lk(q_mutex_);
            q_ = parsed;
        }
    }

private:
    int sockfd_;
    std::atomic<bool> running_;
    std::thread reader_thread_;
    std::mutex q_mutex_;
    std::vector<double> q_;
};

// Minimal test main when built standalone (the project already links this source into main executable,
// but having a small test main helps if you compile this file separately during development).
#ifdef X7_TCP_CLIENT_TEST_MAIN
int main(int argc, char **argv)
{
    X7TcpClient c;
    if (!c.start("127.0.0.1", 8000))
    {
        std::cerr << "Failed to connect" << std::endl;
        return 1;
    }

    for (int i = 0; i < 10; ++i)
    {
        c.send_get_state();
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        auto q = c.get_latest_q();
        std::cout << "q:";
        for (double v : q) std::cout << " " << v;
        std::cout << std::endl;
    }

    c.stop();
    return 0;
}
#endif

#include "a10_tcp_client.hpp"

A10TcpClient::A10TcpClient()
  : sockfd_(-1), running_(false)
{}

A10TcpClient::~A10TcpClient()
{
    stop();
}

bool A10TcpClient::start(const std::string &host, uint16_t port)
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
    reader_thread_ = std::thread(&A10TcpClient::readerLoop, this);
    return true;
}

void A10TcpClient::stop()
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

bool A10TcpClient::send_get_state()
{
    return send_line("GET_STATE\n");
}

bool A10TcpClient::send_set_joints(const std::vector<double> &q)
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

std::vector<double> A10TcpClient::get_latest_q()
{
    std::lock_guard<std::mutex> lk(q_mutex_);
    return q_;
}

bool A10TcpClient::send_line(const std::string &line)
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

void A10TcpClient::readerLoop()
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

void A10TcpClient::process_line(const std::string &line)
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

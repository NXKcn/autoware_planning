#include <acfw/rte/exec/AppBootstrap.h>
#include <acfw/rte/services/Logger.h>

using namespace acfw::rte;

int main(int argc, char* argv[])
{
    (void)argc;
    (void)argv;

    services::DltLogService dlt;
    services::Logger::RegisterSink(dlt);

    services::Logger::SetLogLevel(services::LogLevel::WARN);

    exec::AppBootstrap bootstrap;
    auto res = bootstrap.run();
    if (!!res)
    {
        ErrorLog("Fails to bootstrap with error = %s.", res.message());
    }

    return 0;
}
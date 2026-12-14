//! Which vehicles to connect to: each has a name of its own and an address.

/// Each vehicle gets a window, so this is as many as are practical to watch.
pub const MAX_VEHICLES: usize = 4;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VehicleAddress {
    pub name: String,
    pub host: String,
    pub port: u16,
}

/// `host:port`, with brackets round an IPv6 address so that the port can be told from it.
pub fn host_and_port(host: &str, port: u16) -> String {
    if host.contains(':') {
        format!("[{host}]:{port}")
    } else {
        format!("{host}:{port}")
    }
}

/// One `name=host:port` argument per vehicle. With no arguments there is one, on the simulator's
/// published port.
pub fn parse_fleet(args: impl IntoIterator<Item = String>) -> Result<Vec<VehicleAddress>, String> {
    let mut fleet: Vec<VehicleAddress> = Vec::new();
    for arg in args {
        let vehicle =
            parse_vehicle(&arg).ok_or_else(|| format!("expected name=host:port, not \"{arg}\""))?;
        if fleet.len() == MAX_VEHICLES {
            return Err(format!("at most {MAX_VEHICLES} vehicles"));
        }
        for other in &fleet {
            if other.name.eq_ignore_ascii_case(&vehicle.name) {
                return Err(format!("two vehicles are named \"{}\"", vehicle.name));
            }
            if other.host == vehicle.host && other.port == vehicle.port {
                let address = host_and_port(&vehicle.host, vehicle.port);
                return Err(format!(
                    "\"{}\" and \"{}\" have the same address ({address})",
                    other.name, vehicle.name
                ));
            }
        }
        fleet.push(vehicle);
    }
    if fleet.is_empty() {
        fleet.push(VehicleAddress {
            name: "vehicle".to_string(),
            host: "127.0.0.1".to_string(),
            port: 5760,
        });
    }
    Ok(fleet)
}

fn parse_vehicle(arg: &str) -> Option<VehicleAddress> {
    let (name, address) = arg.split_once('=')?;
    let (host, port) = address.rsplit_once(':')?;
    // An IPv6 address is written in brackets to keep its colons apart from the port's; they are
    // not part of the address.
    let bracketed = host.strip_prefix('[').and_then(|h| h.strip_suffix(']'));
    let host = bracketed.unwrap_or(host);
    let name = name.trim();
    if name.is_empty() || host.is_empty() {
        return None;
    }
    Some(VehicleAddress {
        name: name.to_string(),
        host: host.to_string(),
        port: port.parse().ok()?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(args: &[&str]) -> Result<Vec<VehicleAddress>, String> {
        parse_fleet(args.iter().map(|arg| arg.to_string()))
    }

    fn address(name: &str, host: &str, port: u16) -> VehicleAddress {
        VehicleAddress {
            name: name.to_string(),
            host: host.to_string(),
            port,
        }
    }

    #[test]
    fn each_argument_is_a_named_vehicle() {
        assert_eq!(
            parse(&["alpha=127.0.0.1:5760", "bravo=sitl:5770"]),
            Ok(vec![
                address("alpha", "127.0.0.1", 5760),
                address("bravo", "sitl", 5770),
            ])
        );
    }

    #[test]
    fn no_arguments_means_the_simulator() {
        assert_eq!(parse(&[]), Ok(vec![address("vehicle", "127.0.0.1", 5760)]));
    }

    #[test]
    fn a_badly_formed_argument_is_refused() {
        for arg in ["alpha", "alpha=host", "=host:1", "alpha=:1", "alpha=host:x"] {
            assert!(parse(&[arg]).is_err(), "{arg}");
        }
    }

    #[test]
    fn an_ipv6_address_is_written_in_brackets_and_used_without_them() {
        let fleet = parse(&["a=[::1]:5760"]).expect("understood");
        assert_eq!(fleet[0], address("a", "::1", 5760));
        assert_eq!(host_and_port(&fleet[0].host, fleet[0].port), "[::1]:5760");
        assert!(std::net::ToSocketAddrs::to_socket_addrs(&("::1", 5760)).is_ok());
    }

    #[test]
    fn names_and_addresses_must_be_unique() {
        let same_name = parse(&["alpha=a:1", "Alpha=b:2"]);
        assert!(same_name.unwrap_err().contains("named"));
        let same_address = parse(&["alpha=a:1", "bravo=a:1"]);
        assert!(same_address.unwrap_err().contains("same address"));
    }

    #[test]
    fn there_can_be_four_vehicles_but_not_five() {
        let four = ["a=h:1", "b=h:2", "c=h:3", "d=h:4"];
        assert_eq!(parse(&four).map(|fleet| fleet.len()), Ok(4));
        let five = ["a=h:1", "b=h:2", "c=h:3", "d=h:4", "e=h:5"];
        assert!(parse(&five).unwrap_err().contains("at most 4"));
    }
}

const VERSION: &str = env!("CARGO_PKG_VERSION");

#[cfg(feature = "allow_filesystem")]
fn main() {
    use clap::Parser;
    use rs_opw_kinematics::constraints::BY_PREV;
    use rs_opw_kinematics::urdf;
    use std::fs::File;
    use std::io::{self, Read};

    fn print_usage() {
        println!(
            "This command line utility extracts OPW parameters \
              \nfor OPW robots from URDF or XACRO files. \
              \n\nIf XACRO file is used, it must contain joint descriptions directly, file \
              \ninclusions are not followed. The function ${{radians(degrees)}} is supported. \
              \nWhile both parameters and constraints are printed out, constraints are not \
              \npart of the OPW parameters. \
              \n\nThis tool is Free software under BSD 3, hosted in repository \
              \nhttps://github.com/bourumir-wyngs/rs-opw-kinematics \
              \nData from ROS industrial (https://github.com/ros-industrial) were used for testing,\
              \nlicense files in tests/data contain exact origins\n"
        );

        println!("\nUsage: rs-opw-kinematics urdf_file.urdf");
    }

    fn read_file(file_name: &str) -> io::Result<String> {
        let mut file = File::open(file_name)?;
        let mut content = String::new();
        file.read_to_string(&mut content)?;
        Ok(content)
    }

    #[derive(Parser)]
    #[command(author, version, about, long_about = None)]
    struct Cli {
        /// The file to read
        file: Option<String>,
    }

    println!("rs-opw-kinematics URDF extractor {VERSION} by Bourumir Wyngs.\n");

    let cli = Cli::parse();

    if let Some(file_name) = cli.file {
        match read_file(&file_name) {
            Ok(content) => match urdf::UrdfChain::from_joint_names(&content, None)
                .and_then(|chain| Ok((chain.parameters, chain.constraints(BY_PREV)?)))
            {
                Ok((parameters, constraints)) => {
                    println!(
                        "OPW parameters:\n{}\nJoint limits:\n{}",
                        parameters.to_yaml(),
                        constraints.to_yaml()
                    );
                }
                Err(e) => println!("Error: {}", e),
            },
            Err(e) => println!("Error reading file: {}", e),
        }
    } else {
        print_usage();
    }
}

#[cfg(not(feature = "allow_filesystem"))]
fn main() {
    println!("rs-opw-kinematics {VERSION}, CLI not built.");
}

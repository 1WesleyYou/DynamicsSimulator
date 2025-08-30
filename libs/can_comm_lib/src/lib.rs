pub fn add(left: u64, right: u64) -> u64 {
    left + right
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_works() {
        let result = add(2, 2);
        assert_eq!(result, 4);
    }
}

pub mod can_comm_mod {
    use byteorder::{ByteOrder, LittleEndian};
    use libs::common::board_tar;
    use socketcan::{CanFrame, CanSocket, EmbeddedFrame, Id, Socket, StandardId};

    // stm32 to orangepi
    struct can_pack103 {
        pitch: f32,
        yaw: f32,
    }

    struct can_pack104 {
        mag1: f32,
        mag2: f32,
    }

    struct can_pack105 {
        roll: f32,
        mag3: f32,
    }

    struct can_pack204 {
        mag2: f32,
        mag3: f32,
    }

    struct can_pack205 {
        roll: f32,
        mag1: f32,
    }

    // orangepi to stm32
    struct can_pack110 {
        board1_mag1: f32,
        board1_mag2: f32,
    }

    struct can_pack111 {
        board1_mag3: f32,
        board2_mag1: f32,
    }

    type can_pack203 = can_pack103;

    type can_pack303 = can_pack103;
    type can_pack304 = can_pack104;
    type can_pack305 = can_pack105;

    type can_pack403 = can_pack203;
    type can_pack404 = can_pack204;
    type can_pack405 = can_pack205;

    type can_pack210 = can_pack110;
    type can_pack211 = can_pack111;
    type can_pack310 = can_pack110;
    type can_pack311 = can_pack111;
    type can_pack410 = can_pack110;
    type can_pack411 = can_pack111;

    pub struct CanComm {
        // receive pack id starts from 0x100
        can_receive_pack1: can_pack103,
        can_receive_pack2: can_pack104,
        can_receive_pack3: can_pack105,
        can_receive_pack4: can_pack203,
        can_receive_pack5: can_pack204,
        can_receive_pack6: can_pack205,
        can_receive_pack7: can_pack303,
        can_receive_pack8: can_pack304,
        can_receive_pack9: can_pack305,
        can_receive_pack10: can_pack403,
        can_receive_pack11: can_pack404,
        can_receive_pack12: can_pack405,

        // transmit pack id starts from 0x110
        can_transmit_pack1: can_pack110,
        can_transmit_pack2: can_pack111,
        can_transmit_pack3: can_pack210,
        can_transmit_pack4: can_pack211,
        can_transmit_pack5: can_pack310,
        can_transmit_pack6: can_pack311,
        can_transmit_pack7: can_pack410,
        can_transmit_pack8: can_pack411,

        cs: CanSocket,
    }

    impl CanComm {
        pub fn new(cs_: CanSocket) -> Self {
            CanComm {
                can_receive_pack1: (can_pack103 {
                    pitch: (0.0),
                    yaw: (0.0),
                }),
                can_receive_pack2: (can_pack104 {
                    mag1: (0.0),
                    mag2: (0.0),
                }),
                can_receive_pack3: (can_pack105 {
                    roll: (0.0),
                    mag3: (0.0),
                }),
                can_receive_pack4: (can_pack203 {
                    pitch: (0.0),
                    yaw: (0.0),
                }),
                can_receive_pack5: (can_pack204 {
                    mag2: (0.0),
                    mag3: (0.0),
                }),
                can_receive_pack6: (can_pack205 {
                    roll: (0.0),
                    mag1: (0.0),
                }),
                can_receive_pack7: (can_pack303 {
                    pitch: (0.0),
                    yaw: (0.0),
                }),
                can_receive_pack8: (can_pack304 {
                    mag1: (0.0),
                    mag2: (0.0),
                }),
                can_receive_pack9: (can_pack305 {
                    roll: (0.0),
                    mag3: (0.0),
                }),
                can_receive_pack10: (can_pack403 {
                    pitch: (0.0),
                    yaw: (0.0),
                }),
                can_receive_pack11: (can_pack404 {
                    mag2: (0.0),
                    mag3: (0.0),
                }),
                can_receive_pack12: (can_pack405 {
                    roll: (0.0),
                    mag1: (0.0),
                }),
                can_transmit_pack1: (can_pack110 {
                    board1_mag1: (0.0),
                    board1_mag2: (0.0),
                }),
                can_transmit_pack2: (can_pack111 {
                    board1_mag3: (0.0),
                    board2_mag1: (0.0),
                }),
                can_transmit_pack3: (can_pack210 {
                    board1_mag1: (0.0),
                    board1_mag2: (0.0),
                }),
                can_transmit_pack4: (can_pack211 {
                    board1_mag3: (0.0),
                    board2_mag1: (0.0),
                }),
                can_transmit_pack5: (can_pack310 {
                    board1_mag1: (0.0),
                    board1_mag2: (0.0),
                }),
                can_transmit_pack6: (can_pack311 {
                    board2_mag1: (0.0),
                    board1_mag3: (0.0),
                }),
                can_transmit_pack7: (can_pack410 {
                    board1_mag2: (0.0),
                    board1_mag1: (0.0),
                }), 
                can_transmit_pack8: (can_pack411 {
                    board1_mag3: (0.0),
                    board2_mag1: (0.0),
                }),
                cs: (cs_),
            }
        }
	
       pub fn check_can_ids(&mut self) -> bool {
    	if let Ok(frame) = self.cs.read_frame() {
        	if let Id::Standard(id) = frame.id() {
            	match id.as_raw() {
                	0x203 | 0x204 | 0x205 => {
                    	return true; // 收到匹配 ID
                	}
                	_ => {}
            		}
        	}
    	}
    		false // 没收到目标 ID
	}
	pub fn receive_handle(&mut self) -> Result<(), Box<dyn std::error::Error>> {
            // todo: 发包
            let frame = self.cs.read_frame()?;
            let frame_id = frame.id();
            let frame_data = frame.data();
            // println!("frame_data: {} {} {} {} {} {} {} {}", frame_data[0], frame_data[1], frame_data[2], frame_data[3], frame_data[4], frame_data[5], frame_data[6], frame_data[7]);
            match frame_id {
                Id::Standard(id) => match id.as_raw() {
                    0x103 => {
                        let data = frame_data; // 获取数据部分，返回&[u8]
                        if data.len() >= 8 {
                            // println!("Received 0x103 packet.");
                            // 确保数据长度至少有8字节
                            let float1 = LittleEndian::read_f32(&data[0..4]); // 读取第一个浮点数
                            let float2 = LittleEndian::read_f32(&data[4..8]); // 读取第二个浮点数
                            self.can_receive_pack1.pitch = float1;
                            self.can_receive_pack1.yaw = float2;
                        }
                    }
                    0x104 => {
                        let data = frame_data; // 获取数据部分，返回&[u8]
                        if data.len() >= 8 {
                            // println!("Received 0x104 packet.");
                            // 确保数据长度至少有8字节
                            let float1 = LittleEndian::read_f32(&data[0..4]); // 读取第一个浮点数
                            let float2 = LittleEndian::read_f32(&data[4..8]); // 读取第二个浮点数
                            self.can_receive_pack2.mag1 = float1;
                            self.can_receive_pack2.mag2 = float2;
                        }
                    }
                    0x105 => {
                        let data = frame_data; // 获取数据部分，返回&[u8]
                        if data.len() >= 8 {
                            // println!("Received 0x105 packet.");
                            // 确保数据长度至少有4字节
                            let float1 = LittleEndian::read_f32(&data[0..4]); // 读取第一个浮点数
                            let float2 = LittleEndian::read_f32(&data[4..8]); // 读取第二个浮点数
                            self.can_receive_pack3.roll = float1;
                            self.can_receive_pack3.mag3 = float2;
                        }
                    }
                    // 0x204 => {
                    //     let data = frame_data; // 获取数据部分，返回&[u8]
                    //     if data.len() >= 8 {
                    //         // 确保数据长度至少有8字节
                    //         let float1 = LittleEndian::read_f32(&data[0..4]); // 读取第一个浮点数
                    //         let float2 = LittleEndian::read_f32(&data[4..8]); // 读取第二个浮点数
                    //         let float3: f32 = -0.0004_f32 * float1 * float1 - 0.1274_f32 * float1 + 104.86_f32;
                    //         let float4: f32 = -0.0004_f32 * float2 * float2 - 0.1274_f32 * float2 + 104.86_f32;
                    //         // println!("board2_mag2: {}, board2_mag3: {}", float3, float4);
                    //     }
                    // }
                    // 0x205 => {
                    //     let data = frame_data; // 获取数据部分，返回&[u8]
                    //     if data.len() >= 8 {
                    //         // 确保数据长度至少有8字节
                    //         let float1 = LittleEndian::read_f32(&data[0..4]); // 读取第一个浮点数
                    //         let float2 = LittleEndian::read_f32(&data[4..8]); // 读取第二个浮点数
                    //         let float3: f32 =  -0.0004_f32 * float2 * float2 - 0.1274_f32 * float2 + 104.86_f32;
                    //         // println!("roll: {}, board2_mag1: {}", float1, float3);
                    //     }
                    // }
                    0x203 => {
                        let data = frame_data;
                        if data.len() >= 8 {
                            // println!("Received 0x203 packet.");
                            // 确保数据长度至少有8字节
                            let float1 = LittleEndian::read_f32(&data[0..4]); // 读取第一个浮点数
                            let float2 = LittleEndian::read_f32(&data[4..8]); // 读取第二个浮点数
                            self.can_receive_pack4.pitch = float1;
                            self.can_receive_pack4.yaw = float2;
                        }
                    }
                    0x204 => {
                        let data = frame_data;
                        if data.len() >= 8 {
                            // println!("Received 0x204 packet.");
                            // 确保数据长度至少有8字节
                            let float1 = LittleEndian::read_f32(&data[0..4]); // 读取第一个浮点数
                            let float2 = LittleEndian::read_f32(&data[4..8]); // 读取第二个浮点数
                            self.can_receive_pack5.mag2 = float1;
                            self.can_receive_pack5.mag3 = float2;
                        }
                    }
                    0x205 => {
                        let data = frame_data;
                        if data.len() >= 8 {
                            // println!("Received 0x205 packet.");
                            let float1 = LittleEndian::read_f32(&data[0..4]); // 读取第一个浮点数
                            let float2 = LittleEndian::read_f32(&data[4..8]); // 读取第二个浮点数
                            self.can_receive_pack6.roll = float1;
                            self.can_receive_pack6.mag1 = float2;
                        }
                    }
                    0x303 => {
                        let data = frame_data; // 获取数据部分，返回&[u8]
                        if data.len() >= 8 {
                            println!("Received 0x303 packet.");
                            // 确保数据长度至少有8字节
                            let float1 = LittleEndian::read_f32(&data[0..4]); // 读取第一个浮点数
                            let float2 = LittleEndian::read_f32(&data[4..8]); // 读取第二个浮点数
                            self.can_receive_pack7.pitch = float1;
                            self.can_receive_pack7.yaw = float2;
                        }
                    }
                    0x304 => {
                        let data = frame_data; // 获取数据部分，返回&[u8]
                        if data.len() >= 8 {
                            println!("Received 0x304 packet.");
                            // 确保数据长度至少有8字节
                            let float1 = LittleEndian::read_f32(&data[0..4]); // 读取第一个浮点数
                            let float2 = LittleEndian::read_f32(&data[4..8]); // 读取第二个浮点数
                            self.can_receive_pack8.mag1 = float1;
                            self.can_receive_pack8.mag2 = float2;
                        }
                    }
                    0x305 => {
                        let data = frame_data; // 获取数据部分，返回&[u8]
                        if data.len() >= 8 {
                            println!("Received 0x305 packet.");
                            // 确保数据长度至少有4字节
                            let float1 = LittleEndian::read_f32(&data[0..4]); // 读取第一个浮点数
                            let float2 = LittleEndian::read_f32(&data[4..8]); // 读取第二个浮点数
                            self.can_receive_pack9.roll = float1;
                            self.can_receive_pack9.mag3 = float2;
                        }
                    }
                    0x403 => {
                        let data = frame_data;
                        if data.len() >= 8 {
                            println!("Received 0x403 packet.");
                            // 确保数据长度至少有8字节
                            let float1 = LittleEndian::read_f32(&data[0..4]); // 读取第一个浮点数
                            let float2 = LittleEndian::read_f32(&data[4..8]); // 读取第二个浮点数
                            self.can_receive_pack10.pitch = float1;
                            self.can_receive_pack10.yaw = float2;
                        }
                    }
                    0x404 => {
                        let data = frame_data;
                        if data.len() >= 8 {
                            println!("Received 0x404 packet.");
                            // 确保数据长度至少有8字节
                            let float1 = LittleEndian::read_f32(&data[0..4]); // 读取第一个浮点数
                            let float2 = LittleEndian::read_f32(&data[4..8]); // 读取第二个浮点数
                            self.can_receive_pack11.mag2 = float1;
                            self.can_receive_pack11.mag3 = float2;
                        }
                    }
                    0x405 => {
                        let data = frame_data;
                        if data.len() >= 8 {
                            println!("Received 0x405 packet.");
                            // 确保数据长度至少有8字节
                            let float1 = LittleEndian::read_f32(&data[0..4]); // 读取第一个浮点数
                            let float2 = LittleEndian::read_f32(&data[4..8]); // 读取第二个浮点数
                            self.can_receive_pack12.roll = float1;
                            self.can_receive_pack12.mag1 = float2;
                        }
                    }
                    _ => {} // 忽略其他ID的帧
                },
                _ => {} // 忽略扩展帧
            }
            if cfg!(debug_assertions) {
                // println!(
                //     "pitch: {}, yaw: {}, roll: {}, mag1: {}, mag2: {}, mag3: {}",
                //     self.can_receive_pack1.pitch,
                //     self.can_receive_pack1.yaw,
                //     self.can_receive_pack3.roll,
                //     self.can_receive_pack2.mag1,
                //     self.can_receive_pack2.mag2,
                //     self.can_receive_pack3.mag3
                // );
            }
            Ok(())
        } // fn receive handle

        pub fn update_tx_data(&mut self, b1: board_tar) {
            self.can_transmit_pack1.board1_mag1 = b1.m1;
            self.can_transmit_pack1.board1_mag2 = b1.m2;
            self.can_transmit_pack2.board1_mag3 = b1.m3;
        }

        // todo:
        pub fn transmit_handle(
            &mut self,
            tar: board_tar,
        ) -> Result<(), Box<dyn std::error::Error>> {
            self.update_tx_data(tar);
            let byte_1: &mut [u8] = &mut [0, 0, 0, 0];
            let byte_2: &mut [u8] = &mut [0, 0, 0, 0];

            let id = StandardId::new(0x110).unwrap();
            LittleEndian::write_f32(byte_1, self.can_transmit_pack1.board1_mag1);
            LittleEndian::write_f32(byte_2, self.can_transmit_pack1.board1_mag2);
            let frame = CanFrame::new(id, &[byte_1, byte_2].concat()).unwrap();

            self.cs.write_frame(&frame);

            let byte_3: &mut [u8] = &mut [0, 0, 0, 0];
            let byte_4: &mut [u8] = &mut [0, 0, 0, 0];

            LittleEndian::write_f32(byte_3, self.can_transmit_pack2.board1_mag3);
            LittleEndian::write_f32(byte_4, self.can_transmit_pack2.board2_mag1);
            let id = StandardId::new(0x111).unwrap();
            let frame = CanFrame::new(id, &[byte_3, byte_4].concat()).unwrap();

            self.cs.write_frame(&frame);
            Ok(())
        }

        pub fn mag1(&self) -> f32 {
            self.can_receive_pack2.mag1
        }

        pub fn mag2(&self) -> f32 {
            self.can_receive_pack2.mag2
        }

        pub fn mag3(&self) -> f32 {
            self.can_receive_pack3.mag3
        }

        pub fn mag21(&self) -> f32 {
            self.can_receive_pack6.mag1
        }

        pub fn mag22(&self) -> f32 {
            self.can_receive_pack5.mag2
        }

        pub fn mag23(&self) -> f32 {
            self.can_receive_pack5.mag3
        }

        pub fn yaw(&self) -> f32 {
            self.can_receive_pack1.yaw
        }

        pub fn pitch(&self) -> f32 {
            self.can_receive_pack1.pitch
        }

        pub fn roll(&self) -> f32 {
            self.can_receive_pack3.roll
        }

        pub fn read_frame_id(&self) -> Result<u32, Box<dyn std::error::Error>> {
            let frame = self.cs.read_frame()?;
            let id = match frame.id() {
                socketcan::Id::Standard(id) => id.as_raw() as u32,
                socketcan::Id::Extended(id) => id.as_raw(), // 支持扩展帧时使用
            };
            Ok(id)
        }


    }
}

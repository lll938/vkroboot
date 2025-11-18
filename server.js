// SIAR控制器 - 基于SIAR V2.0协议
class SIARController {
    constructor() {
        this.port = null;
        this.reader = null;
        this.writer = null;
        this.isConnected = false;
        this.reading = false;
        this.responseCallbacks = new Map();
        this.readBuffer = new Uint8Array(0);
        
        // 根据寄存器定义设置真实地址
        this.controlModeAddress = 33;           // REG_OPERATING_MODE
        this.torqueEnableAddress = 512;         // REG_TORQUE_ENABLE
        this.goalPositionAddress = 532;         // REG_GOAL_POSITION
        this.goalVelocityAddress = 528;         // REG_GOAL_VELOCITY
        this.goalCurrentAddress = 526;          // REG_GOAL_CURRENT
        this.presentPositionAddress = 552;      // REG_PRESENT_POSITION
        this.presentVelocityAddress = 548;      // REG_PRESENT_VELOCITY
        this.presentCurrentAddress = 546;       // REG_PRESENT_CURRENT
        this.presentTemperatureAddress = 571;   // REG_PRESENT_MOTOR_TEMPERATURE
        this.presentVoltageAddress = 568;       // REG_PRESENT_INPUT_VOLTAGE
        this.baudrateAddress = 12;              // REG_BAUD_RATE
        this.deviceIdAddress = 7;               // REG_ID
        this.errorStatusAddress = 153;          // REG_ERROR_CODE
        this.operatingModeAddress = 33;         // REG_OPERATING_MODE
        this.firmwareVersionAddress = 4;        // REG_MAJOR_FIRMWARE_VERSION
        this.modelNumberAddress = 0;            // REG_MODEL_NUMBER

        // 新增校准相关寄存器地址
        this.calibrationAddress = 403;          // REG_CALIBRATION
        this.calibrationVoltageAddress = 404;   // REG_CALIBRATION_VOLTAGE
        this.homingOffsetAddress = 52;          // REG_HOMING_OFFSET

        // 错误状态位定义
        this.errorBits = {
            0: { name: '过压保护', bit: 0 },
            1: { name: '过流保护', bit: 1 },
            2: { name: '过温保护', bit: 2 },
            3: { name: '编码器错误', bit: 3 },
            4: { name: '通信错误', bit: 4 },
            5: { name: '堵转保护', bit: 5 },
            6: { name: '欠压保护', bit: 6 },
            7: { name: '超速保护', bit: 7 }
        };

        // 控制模式定义
        this.controlModes = {
            0: { name: '电流模式', address: 0x21 },
            1: { name: '速度模式', address: 0x21 },
            3: { name: '位置模式', address: 0x21 },
            6: { name: 'MIT模式', address: 0x21 }
        };

        // 操作模式映射
        this.modeNames = {
            0: '电流模式',
            1: '速度模式', 
            3: '位置模式',
            6: 'MIT模式'
        };

        // 实时监控相关属性
        this.isScanning = false;
        this.currentScanId = 1;
        this.scanInterval = null;
        this.onStatusUpdate = null; // 状态更新回调
        this.scanCancelled = false; // 扫描取消标志
        
        // 添加智能监控功能
        this.smartMonitor = new SmartMonitor();
        this.dataHistory = new DataHistory(100); // 保存100个数据点
        
        // 监控相关属性
        this.monitoringStats = {
            activeDevices: new Set(),
            totalUpdates: 0,
            lastUpdateTime: Date.now()
        };

        // 新增：设备监控管理
        this.activeMonitorings = new Map(); // deviceId -> monitoringInfo
        this.currentMonitoringDevice = null;
    }

    // ========== 设备校准相关方法 ==========

    // 读取校准结果 - 返回校准后的实际数值
    async readCalibrationResult(deviceId) {
        console.log(`读取设备 ${deviceId} 校准结果`);
        
        try {
            const packet = this.buildReadPacket(deviceId, this.calibrationAddress, 1);
            const response = await this.sendDataWithCallback(deviceId, 0x02, packet, 500);
            
            if (response && response.error === 0 && response.parameters.length >= 1) {
                const result = response.parameters[0];
                console.log(`校准结果数值: ${result}`);
                
                // 直接返回设备反馈的数值，不进行状态转换
                return {
                    value: result,
                    rawValue: result,
                    displayText: result.toString()
                };
            }
            throw new Error('读取校准结果失败');
            
        } catch (error) {
            console.error(`读取设备 ${deviceId} 校准结果失败:`, error);
            
            return {
                value: -1,
                rawValue: -1,
                displayText: '-1',
                error: error.message
            };
        }
    }

    // 设备校准 - 发送校准指令并返回结果
    async calibrateDevice(deviceId) {
        console.log(`校准设备 ${deviceId}`);
        
        // 发送校准指令51到REG_CALIBRATION寄存器
        const data = [51];
        const packet = this.buildWritePacket(deviceId, this.calibrationAddress, data);
        const response = await this.sendDataWithCallback(deviceId, 0x03, packet, 2000);
        
        if (response && response.error === 0) {
            console.log('设备校准指令发送成功');
            
            // 等待一段时间后读取校准结果
            await new Promise(resolve => setTimeout(resolve, 1500));
            
            // 读取校准后的数值
            const result = await this.readCalibrationResult(deviceId);
            return {
                success: true,
                calibrationValue: result.value,
                rawData: result
            };
        }
        throw new Error('设备校准失败');
    }

    // 保存零位 - 发送指令1并设置当前位置为零位
    async saveZeroPosition(deviceId) {
        console.log(`保存设备 ${deviceId} 零位`);
        
        try {
            // 第1步：读取当前位置
            const currentPosition = await this.readPosition(deviceId);
            console.log(`当前位置: ${currentPosition}`);
            
            // 第2步：设置Homing Offset为当前位置的负值
            const homingOffset = -currentPosition;
            const offsetData = [
                homingOffset & 0xFF,
                (homingOffset >> 8) & 0xFF,
                (homingOffset >> 16) & 0xFF,
                (homingOffset >> 24) & 0xFF
            ];
            
            const offsetPacket = this.buildWritePacket(deviceId, this.homingOffsetAddress, offsetData);
            const offsetResponse = await this.sendDataWithCallback(deviceId, 0x03, offsetPacket, 1000);
            
            if (offsetResponse && offsetResponse.error === 0) {
                console.log('零位偏移设置成功');
                
                // 第3步：发送保存零位指令1到REG_CALIBRATION寄存器
                const saveData = [1];
                const savePacket = this.buildWritePacket(deviceId, this.calibrationAddress, saveData);
                const saveResponse = await this.sendDataWithCallback(deviceId, 0x03, savePacket, 1000);
                
                if (saveResponse && saveResponse.error === 0) {
                    console.log('保存零位指令发送成功');
                    
                    // 等待一段时间后读取校准结果
                    await new Promise(resolve => setTimeout(resolve, 1000));
                    
                    // 读取保存零位后的数值
                    const result = await this.readCalibrationResult(deviceId);
                    return {
                        success: true,
                        calibrationValue: result.value,
                        position: currentPosition,
                        homingOffset: homingOffset,
                        rawData: result
                    };
                }
            }
            throw new Error('保存零位失败');
            
        } catch (error) {
            console.error('保存零位过程中出错:', error);
            throw error;
        }
    }

    // 设置校准电压
    async setCalibrationVoltage(deviceId, voltage) {
        console.log(`设置设备 ${deviceId} 校准电压: ${voltage}`);
        
        const data = [voltage];
        const packet = this.buildWritePacket(deviceId, this.calibrationVoltageAddress, data);
        const response = await this.sendDataWithCallback(deviceId, 0x03, packet, 1000);
        
        if (response && response.error === 0) {
            console.log('校准电压设置成功');
            return true;
        }
        throw new Error('设置校准电压失败');
    }

    // ========== 增强的位置控制方法 ==========

    // 实时位置控制（带防抖）
    async setRealTimePosition(deviceId, position) {
        console.log(`实时设置设备 ${deviceId} 位置: ${position}`);
        
        const data = [
            position & 0xFF,
            (position >> 8) & 0xFF,
            (position >> 16) & 0xFF,
            (position >> 24) & 0xFF
        ];
        
        const packet = this.buildWritePacket(deviceId, this.goalPositionAddress, data);
        
        try {
            // 使用较短的超时时间，不等待响应（实时控制）
            await this.sendData(packet);
            return true;
        } catch (error) {
            console.warn(`实时位置设置可能失败: ${error.message}`);
            return false;
        }
    }

    // ========== 设备监控管理方法 ==========

    // 启动设备监控
    startDeviceMonitoring(deviceId, onStatusUpdate = null) {
        console.log(`启动设备 ${deviceId} 的实时监控`);
        
        // 停止当前监控（如果有）
        this.stopAllMonitoring();
        
        this.currentMonitoringDevice = deviceId;
        
        const monitoringInfo = {
            deviceId: deviceId,
            isMonitoring: true,
            onStatusUpdate: onStatusUpdate,
            startTime: Date.now(),
            updateCount: 0,
            intervalId: null
        };
        
        this.activeMonitorings.set(deviceId, monitoringInfo);
        
        // 启动针对单个设备的监控
        this.startSingleDeviceMonitoring(deviceId, onStatusUpdate);
        
        return monitoringInfo;
    }

    // 启动单个设备监控
    startSingleDeviceMonitoring(deviceId, onStatusUpdate) {
        if (!this.activeMonitorings.has(deviceId)) {
            console.log(`设备 ${deviceId} 不在监控列表中`);
            return;
        }
        
        const monitoringInfo = this.activeMonitorings.get(deviceId);
        
        // 立即执行第一次状态读取
        this.monitorSingleDevice(deviceId, onStatusUpdate);
        
        // 设置定时器，每2秒监控一次
        monitoringInfo.intervalId = setInterval(() => {
            if (monitoringInfo.isMonitoring && this.isConnected) {
                this.monitorSingleDevice(deviceId, onStatusUpdate);
            }
        }, 2000);
    }

    // 监控单个设备
    async monitorSingleDevice(deviceId, onStatusUpdate) {
        if (!this.isConnected || !this.activeMonitorings.has(deviceId)) {
            return;
        }
        
        const monitoringInfo = this.activeMonitorings.get(deviceId);
        
        try {
            console.log(`监控设备 ${deviceId} 状态...`);
            
            const fullStatus = await this.scanFullDeviceStatus(deviceId);
            monitoringInfo.updateCount++;
            
            // 更新数据历史
            this.dataHistory.addDataPoint(deviceId, fullStatus);
            
            // 触发状态更新回调
            if (onStatusUpdate) {
                onStatusUpdate(deviceId, fullStatus, {
                    interval: 2000,
                    history: this.dataHistory.getDeviceHistory(deviceId),
                    stats: {
                        updateCount: monitoringInfo.updateCount,
                        activeDevices: 1,
                        totalUpdates: monitoringInfo.updateCount
                    }
                });
            }
            
        } catch (error) {
            console.log(`设备 ${deviceId} 监控失败: ${error.message}`);
            
            // 监控失败时停止该设备的监控
            this.stopDeviceMonitoring(deviceId);
        }
    }

    // 停止指定设备的监控
    stopDeviceMonitoring(deviceId) {
        if (this.activeMonitorings.has(deviceId)) {
            const monitoringInfo = this.activeMonitorings.get(deviceId);
            monitoringInfo.isMonitoring = false;
            
            if (monitoringInfo.intervalId) {
                clearInterval(monitoringInfo.intervalId);
                monitoringInfo.intervalId = null;
            }
            
            this.activeMonitorings.delete(deviceId);
            console.log(`已停止设备 ${deviceId} 的监控`);
        }
        
        if (this.currentMonitoringDevice === deviceId) {
            this.currentMonitoringDevice = null;
        }
    }

    // 停止所有监控
    stopAllMonitoring() {
        console.log('停止所有设备监控');
        
        for (const [deviceId, monitoringInfo] of this.activeMonitorings.entries()) {
            monitoringInfo.isMonitoring = false;
            
            if (monitoringInfo.intervalId) {
                clearInterval(monitoringInfo.intervalId);
                monitoringInfo.intervalId = null;
            }
        }
        
        this.activeMonitorings.clear();
        this.currentMonitoringDevice = null;
        
        // 同时停止实时扫描
        this.stopRealTimeScan();
    }

    // 获取当前监控状态
    getMonitoringStatus() {
        return {
            currentDevice: this.currentMonitoringDevice,
            activeMonitorings: Array.from(this.activeMonitorings.keys()),
            totalMonitored: this.activeMonitorings.size
        };
    }

    // ========== 设备ID更改改进方法 ==========

    // 改进的设备ID更改方法，带验证
    async changeDeviceIdWithVerification(deviceId, newId, maxRetries = 2) {
        if (newId < 1 || newId > 252) {
            throw new Error('设备ID必须在1-252范围内');
        }
        
        console.log(`更改设备ID: ${deviceId} -> ${newId}，带验证`);
        
        // 第1步：发送更改设备ID命令
        const data = [newId];
        const packet = this.buildWritePacket(deviceId, this.deviceIdAddress, data);
        
        try {
            // 使用较短的超时时间发送更改命令
            const response = await this.sendDataWithCallback(deviceId, 0x03, packet, 800);
            
            if (response && response.error === 0) {
                console.log('设备ID更改命令发送成功，开始验证');
                
                // 第2步：验证设备ID是否真的更改成功
                await this.verifyDeviceIdChange(deviceId, newId, maxRetries);
                return true;
            }
            throw new Error('更改设备ID命令失败');
            
        } catch (error) {
            console.log(`设备ID更改命令发送异常: ${error.message}`);
            
            // 即使命令发送超时，也尝试验证设备ID是否更改成功
            console.log('尝试验证设备ID是否更改成功...');
            try {
                await this.verifyDeviceIdChange(deviceId, newId, maxRetries);
                return true; // 验证成功，说明更改确实成功了
            } catch (verifyError) {
                console.log(`设备ID更改验证失败: ${verifyError.message}`);
                throw new Error(`设备ID更改可能失败: ${verifyError.message}`);
            }
        }
    }

    // 验证设备ID更改是否成功
    async verifyDeviceIdChange(oldId, newId, maxRetries = 2) {
        console.log(`验证设备ID更改: 旧ID=${oldId}, 新ID=${newId}`);
        
        let lastError = null;
        
        for (let attempt = 1; attempt <= maxRetries; attempt++) {
            try {
                console.log(`验证尝试 ${attempt}/${maxRetries}`);
                
                // 尝试用新ID PING设备
                const pingPacket = this.buildPingPacket(newId);
                const response = await this.sendDataWithCallback(newId, 0x01, pingPacket, 500);
                
                if (response && response.error === 0) {
                    console.log(`✓ 设备ID更改验证成功: 设备现在响应ID ${newId}`);
                    return true;
                }
                
            } catch (error) {
                console.log(`验证尝试 ${attempt} 失败: ${error.message}`);
                lastError = error;
                
                // 等待后重试
                if (attempt < maxRetries) {
                    await new Promise(resolve => setTimeout(resolve, 300));
                }
            }
        }
        
        // 如果新ID验证失败，尝试用旧ID验证设备是否还在
        console.log('新ID验证失败，尝试用旧ID验证设备状态');
        try {
            const oldPingPacket = this.buildPingPacket(oldId);
            const oldResponse = await this.sendDataWithCallback(oldId, 0x01, oldPingPacket, 500);
            
            if (oldResponse && oldResponse.error === 0) {
                throw new Error('设备仍然响应旧ID，更改可能未生效');
            } else {
                throw new Error('设备无响应，更改状态不确定');
            }
        } catch (oldError) {
            console.log(`旧ID验证: ${oldError.message}`);
            throw new Error(`设备ID更改验证失败: ${lastError?.message || '未知错误'}`);
        }
    }

    // 原有的更改设备ID方法（保持兼容性）
    async changeDeviceId(deviceId, newId) {
        if (newId < 1 || newId > 252) {
            throw new Error('设备ID必须在1-252范围内');
        }
        
        const data = [newId];
        const packet = this.buildWritePacket(deviceId, this.deviceIdAddress, data);
        const response = await this.sendDataWithCallback(deviceId, 0x03, packet, 1000);
        
        if (response && response.error === 0) {
            return true;
        }
        throw new Error('更改设备ID失败');
    }

    // ========== 协议通信方法 ==========

    // SIAR协议CRC计算 - 与C++版本完全一致
    calculateCRC(data) {
        let crc_accum = 0x0000;
        const crc_table = [
            0x0000, 0x8005, 0x800F, 0x000A, 0x801B, 0x001E, 0x0014, 0x8011,
            0x8033, 0x0036, 0x003C, 0x8039, 0x0028, 0x802D, 0x8027, 0x0022,
            0x8063, 0x0066, 0x006C, 0x8069, 0x0078, 0x807D, 0x8077, 0x0072,
            0x0050, 0x8055, 0x805F, 0x005A, 0x804B, 0x004E, 0x0044, 0x8041,
            0x80C3, 0x00C6, 0x00CC, 0x80C9, 0x00D8, 0x80DD, 0x80D7, 0x00D2,
            0x00F0, 0x80F5, 0x80FF, 0x00FA, 0x80EB, 0x00EE, 0x00E4, 0x80E1,
            0x00A0, 0x80A5, 0x80AF, 0x00AA, 0x80BB, 0x00BE, 0x00B4, 0x80B1,
            0x8093, 0x0096, 0x009C, 0x8099, 0x0088, 0x808D, 0x8087, 0x0082,
            0x8183, 0x0186, 0x018C, 0x8189, 0x0198, 0x819D, 0x8197, 0x0192,
            0x01B0, 0x81B5, 0x81BF, 0x01BA, 0x81AB, 0x01AE, 0x01A4, 0x81A1,
            0x01E0, 0x81E5, 0x81EF, 0x01EA, 0x81FB, 0x01FE, 0x01F4, 0x81F1,
            0x81D3, 0x01D6, 0x01DC, 0x81D9, 0x01C8, 0x81CD, 0x81C7, 0x01C2,
            0x0140, 0x8145, 0x814F, 0x014A, 0x815B, 0x015E, 0x0154, 0x8151,
            0x8173, 0x0176, 0x017C, 0x8179, 0x0168, 0x816D, 0x8167, 0x0162,
            0x8123, 0x0126, 0x012C, 0x8129, 0x0138, 0x813D, 0x8137, 0x0132,
            0x0110, 0x8115, 0x811F, 0x011A, 0x810B, 0x010E, 0x0104, 0x8101,
            0x8303, 0x0306, 0x030C, 0x8309, 0x0318, 0x831D, 0x8317, 0x0312,
            0x0330, 0x8335, 0x833F, 0x033A, 0x832B, 0x032E, 0x0324, 0x8321,
            0x0360, 0x8365, 0x836F, 0x036A, 0x837B, 0x037E, 0x0374, 0x8371,
            0x8353, 0x0356, 0x035C, 0x8359, 0x0348, 0x834D, 0x8347, 0x0342,
            0x03C0, 0x83C5, 0x83CF, 0x03CA, 0x83DB, 0x03DE, 0x03D4, 0x83D1,
            0x83F3, 0x03F6, 0x03FC, 0x83F9, 0x03E8, 0x83ED, 0x83E7, 0x03E2,
            0x83A3, 0x03A6, 0x03AC, 0x83A9, 0x03B8, 0x83BD, 0x83B7, 0x03B2,
            0x0390, 0x8395, 0x839F, 0x039A, 0x838B, 0x038E, 0x0384, 0x8381,
            0x0280, 0x8285, 0x828F, 0x028A, 0x829B, 0x029E, 0x0294, 0x8291,
            0x82B3, 0x02B6, 0x02BC, 0x82B9, 0x02A8, 0x82AD, 0x82A7, 0x02A2,
            0x82E3, 0x02E6, 0x02EC, 0x82E9, 0x02F8, 0x82FD, 0x82F7, 0x02F2,
            0x02D0, 0x82D5, 0x82DF, 0x02DA, 0x82CB, 0x02CE, 0x02C4, 0x82C1,
            0x8243, 0x0246, 0x024C, 0x8249, 0x0258, 0x825D, 0x8257, 0x0252,
            0x0270, 0x8275, 0x827F, 0x027A, 0x826B, 0x026E, 0x0264, 0x8261,
            0x0220, 0x8225, 0x822F, 0x022A, 0x823B, 0x023E, 0x0234, 0x8231,
            0x8213, 0x0216, 0x021C, 0x8219, 0x0208, 0x820D, 0x8207, 0x0202
        ];
        
        for (let j = 0; j < data.length; j++) {
            let i = ((crc_accum >> 8) ^ data[j]) & 0xFF;
            crc_accum = ((crc_accum << 8) ^ crc_table[i]) & 0xFFFF;
        }
                     
        return crc_accum;
    }

    // 构建SIAR协议数据包 - 完全按照V2.0协议
    buildPacket(deviceId, instruction, parameters = []) {
        // 根据协议：长度 = 参数长度 + 3 (指令1 + CRC2)
        const length = parameters.length + 3;
        
        // 构建从消息头开始的数据包（用于CRC计算）
        const packet = [
            0xFF, 0xFF, 0xFD, 0x00,  // 消息头 + 保留
            deviceId,                 // 设备ID
            length & 0xFF,            // 长度低字节
            (length >> 8) & 0xFF,     // 长度高字节
            instruction               // 指令
        ];
        
        // 添加参数
        packet.push(...parameters);
        
        // 计算CRC：从消息头到参数结束（不包括CRC字段）
        const crcData = new Uint8Array(packet);
        const crc = this.calculateCRC(crcData);
        
        // 添加CRC（低字节在前）
        packet.push(crc & 0xFF);      // CRC低字节
        packet.push((crc >> 8) & 0xFF); // CRC高字节
        
        const finalPacket = new Uint8Array(packet);
        
        // 调试输出
        const hexString = Array.from(finalPacket).map(b => 
            b.toString(16).padStart(2, '0').toUpperCase()
        ).join(' ');
        console.log('构建数据包:', hexString);
        console.log('CRC计算数据:', Array.from(crcData).map(b => 
            b.toString(16).padStart(2, '0').toUpperCase()).join(' '));
        console.log('计算CRC:', crc.toString(16).toUpperCase());
        
        return finalPacket;
    }

    // PING指令
    buildPingPacket(deviceId) {
        return this.buildPacket(deviceId, 0x01); // PING指令
    }

    // READ指令
    buildReadPacket(deviceId, address, length) {
        const params = [
            address & 0xFF,          // 地址低字节
            (address >> 8) & 0xFF,   // 地址高字节
            length & 0xFF,           // 长度低字节
            (length >> 8) & 0xFF     // 长度高字节
        ];
        return this.buildPacket(deviceId, 0x02, params); // READ指令
    }

    // WRITE指令
    buildWritePacket(deviceId, address, data) {
        const params = [
            address & 0xFF,          // 地址低字节
            (address >> 8) & 0xFF    // 地址高字节
        ];
        
        // 添加数据
        params.push(...data);
        
        return this.buildPacket(deviceId, 0x03, params); // WRITE指令
    }

    // REBOOT指令
    buildRebootPacket(deviceId) {
        return this.buildPacket(deviceId, 0x08); // REBOOT指令
    }

    // RESET指令
    buildResetPacket(deviceId, resetMode = 0x01) {
        const params = [resetMode]; // 0x01: 重置除ID之外的所有内容
        return this.buildPacket(deviceId, 0x06, params); // RESET指令
    }

    // 解析SIAR响应数据包
    parseResponse(data) {
        if (data.length < 10) {
            console.log('数据包长度不足:', data.length);
            return null;
        }
        
        // 检查消息头
        if (data[0] !== 0xFF || data[1] !== 0xFF || data[2] !== 0xFD) {
            console.log('消息头不匹配');
            return null;
        }
        
        const deviceId = data[4];
        const length = data[5] | (data[6] << 8);
        const instruction = data[7];
        const error = data[8];
        
        // 参数从第9字节开始，到倒数第3字节结束
        const paramEnd = data.length - 3;
        const parameters = data.slice(9, paramEnd + 1);
        
        // CRC是最后2个字节（低字节在前）
        const crcLow = data[data.length - 2];
        const crcHigh = data[data.length - 1];
        const receivedCRC = (crcHigh << 8) | crcLow;
        
        // 计算CRC校验（从消息头到参数结束，即索引0到data.length-3）
        const crcData = data.slice(0, data.length - 2);
        const calculatedCRC = this.calculateCRC(crcData);
        
        console.log(`CRC校验: 接收=0x${receivedCRC.toString(16).toUpperCase()}, 计算=0x${calculatedCRC.toString(16).toUpperCase()}`);
        
        const crcValid = (receivedCRC === calculatedCRC);
        if (!crcValid) {
            console.warn('CRC校验失败');
        }
        
        return {
            deviceId,
            length,
            instruction,
            error,
            parameters,
            crcValid
        };
    }

    // 连接到串口设备
    async connect(baudRate = 1000000) {
        try {
            if (!navigator.serial) {
                throw new Error('浏览器不支持Web Serial API');
            }
            
            this.port = await navigator.serial.requestPort();
            await this.port.open({ 
                baudRate: baudRate,
                dataBits: 8,
                stopBits: 1,
                parity: 'none'
            });
            
            this.isConnected = true;
            this.startReading();
            return true;
            
        } catch (error) {
            console.error('连接失败:', error);
            return false;
        }
    }

    // 断开连接
    async disconnect() {
        try {
            this.reading = false;
            
            // 停止所有监控
            this.stopAllMonitoring();
            
            if (this.reader) {
                await this.reader.cancel();
                this.reader = null;
            }
            
            if (this.writer) {
                this.writer.releaseLock();
                this.writer = null;
            }
            
            if (this.port) {
                await this.port.close();
                this.port = null;
            }
            
            this.isConnected = false;
            this.responseCallbacks.clear();
            this.readBuffer = new Uint8Array(0);
            return true;
        } catch (error) {
            console.error('断开连接失败:', error);
            return false;
        }
    }

    // 开始读取数据
    async startReading() {
        try {
            this.reading = true;
            
            while (this.port.readable && this.reading) {
                this.reader = this.port.readable.getReader();
                
                try {
                    while (this.reading) {
                        const { value, done } = await this.reader.read();
                        if (done) break;
                        
                        this.handleReceivedData(value);
                    }
                } catch (error) {
                    if (this.reading) {
                        console.error('读取数据错误:', error);
                    }
                } finally {
                    if (this.reader) {
                        this.reader.releaseLock();
                        this.reader = null;
                    }
                }
            }
        } catch (error) {
            console.error('启动读取失败:', error);
        }
    }

    // 处理接收到的数据 - 关键修复：响应指令固定为0x55
    handleReceivedData(data) {
        // 将新数据添加到缓冲区
        const newBuffer = new Uint8Array(this.readBuffer.length + data.length);
        newBuffer.set(this.readBuffer);
        newBuffer.set(data, this.readBuffer.length);
        this.readBuffer = newBuffer;
        
        console.log('收到原始数据:', Array.from(data).map(b => b.toString(16).padStart(2, '0')).join(' '));
        console.log('缓冲区长度:', this.readBuffer.length);
        console.log('查找消息头...');
        console.log('当前缓冲区:', Array.from(this.readBuffer).map(b => b.toString(16).padStart(2, '0')).join(' '));
        
        // 处理缓冲区中的所有完整数据包
        let startIndex = 0;
        while (startIndex < this.readBuffer.length) {
            // 查找消息头
            if (startIndex + 2 < this.readBuffer.length && 
                this.readBuffer[startIndex] === 0xFF && 
                this.readBuffer[startIndex + 1] === 0xFF && 
                this.readBuffer[startIndex + 2] === 0xFD) {
                
                const packetLength = this.getPacketLength(this.readBuffer, startIndex);
                console.log('找到消息头，计算包长度:', packetLength);
                
                if (packetLength > 0 && startIndex + packetLength <= this.readBuffer.length) {
                    // 提取完整数据包
                    const packetData = this.readBuffer.slice(startIndex, startIndex + packetLength);
                    console.log('提取完整数据包:', Array.from(packetData).map(b => b.toString(16).padStart(2, '0')).join(' '));
                    
                    const response = this.parseResponse(packetData);
                    
                    if (response) {
                        console.log('解析成功 - 设备ID:', response.deviceId, 
                                  '指令:', response.instruction.toString(16),
                                  '错误码:', response.error,
                                  '参数长度:', response.parameters.length);
                        
                        // 关键修复：根据协议文档，所有响应指令都是0x55
                        // 使用设备ID和固定响应指令0x55作为回调键
                        const callbackKey = `${response.deviceId}_0x55`;
                        console.log('查找回调:', callbackKey, '存在:', this.responseCallbacks.has(callbackKey));
                        
                        if (this.responseCallbacks.has(callbackKey)) {
                            const callback = this.responseCallbacks.get(callbackKey);
                            console.log('执行回调');
                            callback(response);
                            this.responseCallbacks.delete(callbackKey);
                        } else {
                            console.log('没有找到对应的回调函数，触发数据接收事件');
                            this.onDataReceived(response);
                        }
                    } else {
                        console.log('数据包解析失败');
                    }
                    
                    startIndex += packetLength;
                } else {
                    // 数据包不完整，等待更多数据
                    console.log('数据包不完整，等待更多数据');
                    break;
                }
            } else {
                startIndex++;
            }
        }
        
        // 保留未处理的数据
        if (startIndex > 0) {
            this.readBuffer = this.readBuffer.slice(startIndex);
            console.log('保留未处理数据，新缓冲区长度:', this.readBuffer.length);
        }
    }

    // 获取数据包长度
    getPacketLength(buffer, startIndex) {
        if (startIndex + 6 >= buffer.length) {
            console.log('缓冲区长度不足，无法获取包长度');
            return -1;
        }
        
        const lengthLow = buffer[startIndex + 5];
        const lengthHigh = buffer[startIndex + 6];
        const dataLength = lengthLow + (lengthHigh << 8);
        const packetLength = dataLength + 7; // 数据长度 + 头部(7字节)
        
        console.log(`数据包长度计算: 长度低字节=0x${lengthLow.toString(16)}, 长度高字节=0x${lengthHigh.toString(16)}, 数据长度=${dataLength}, 总长度=${packetLength}`);
        
        // 确保数据包长度不超过缓冲区
        if (startIndex + packetLength > buffer.length) {
            console.log('数据包不完整，需要更多数据');
            return -1; // 数据包不完整
        }
        
        return packetLength;
    }

    // 发送数据并等待响应 - 修复PING问题
    async sendDataWithCallback(deviceId, instruction, data, timeout = 1000) {
        return new Promise((resolve, reject) => {
            // 关键修复：根据协议文档，所有响应指令都是0x55
            // 使用设备ID和固定响应指令0x55作为回调键
            const callbackKey = `${deviceId}_0x55`;
            console.log('设置回调键:', callbackKey, '发送指令:', instruction.toString(16));
            
            // 设置超时
            const timeoutId = setTimeout(() => {
                console.log('响应超时，删除回调:', callbackKey);
                this.responseCallbacks.delete(callbackKey);
                reject(new Error('响应超时'));
            }, timeout);
            
            // 设置回调
            this.responseCallbacks.set(callbackKey, (response) => {
                console.log('回调执行，响应指令:', response.instruction.toString(16));
                clearTimeout(timeoutId);
                resolve(response);
            });
            
            // 发送数据
            this.sendData(data).catch(reject);
        });
    }

    // 发送数据
    async sendData(data) {
        if (!this.port || !this.isConnected) {
            throw new Error('设备未连接');
        }
        
        const hexString = Array.from(data).map(b => 
            b.toString(16).padStart(2, '0').toUpperCase()
        ).join(' ');
        console.log('发送数据:', hexString);
        
        try {
            this.writer = this.port.writable.getWriter();
            await this.writer.write(data);
            this.writer.releaseLock();
            this.writer = null;
        } catch (error) {
            console.error('发送数据失败:', error);
            if (this.writer) {
                this.writer.releaseLock();
                this.writer = null;
            }
            throw error;
        }
    }

    // 数据接收回调
    onDataReceived(data) {
        const event = new CustomEvent('siarDataReceived', { detail: data });
        window.dispatchEvent(event);
    }

    // ========== 扫描功能 ==========

    // 停止扫描
    stopScan() {
        this.scanCancelled = true;
        this.isScanning = false;
        console.log('扫描已停止');
    }

    // 扫描设备 - 显示详细过程（普通扫描）
    async scanDevices(startId, endId, onProgress = null) {
        const foundDevices = [];
        
        // 重置取消标志
        this.scanCancelled = false;
        this.isScanning = true;
        
        console.log('=== 开始扫描设备 ===');
        
        // 发送开始扫描消息
        if (onProgress) {
            onProgress(`开始扫描伺服电机 (IDs ${startId}-${endId})...`, 'info');
        }
        
        for (let id = startId; id <= endId; id++) {
            // 检查是否取消扫描
            if (this.scanCancelled) {
                console.log('扫描已被用户取消');
                if (onProgress) {
                    onProgress('扫描已被用户取消', 'warning');
                }
                break;
            }
            
            try {
                console.log(`扫描设备 ID: ${id}`);
                
                // 实时更新当前扫描状态
                if (onProgress) {
                    onProgress(`扫描 ID ${id}...`, 'scanning');
                }
                
                // 构建PING包
                const packet = this.buildPingPacket(id);
                const response = await this.sendDataWithCallback(id, 0x01, packet, 500);
                
                if (response && response.error === 0) {
                    foundDevices.push(id);
                    console.log(`✓ 找到设备 ${id}，添加到列表`);
                    
                    // 实时显示找到设备
                    if (onProgress) {
                        onProgress(`扫描 ID ${id}... 找到设备`, 'success');
                    }
                } else {
                    console.log(`设备 ${id} 响应错误: ${response ? response.error : '无响应'}`);
                    if (onProgress) {
                        onProgress(`扫描 ID ${id}... 错误: 设备响应错误码 ${response ? response.error : '无响应'}`, 'error');
                    }
                }
                
            } catch (error) {
                console.log(`✗ 设备 ${id} 错误: ${error.message}`);
                
                // 实时显示错误信息
                if (onProgress) {
                    let errorMsg = error.message;
                    if (errorMsg.includes('响应超时')) {
                        errorMsg = '无响应或超时';
                    } else if (errorMsg.includes('CRC校验失败')) {
                        errorMsg = 'CRC校验失败';
                    }
                    onProgress(`扫描 ID ${id}... 错误: ${errorMsg}`, 'error');
                }
            }
            
            // 添加延迟避免过快发送
            await new Promise(resolve => setTimeout(resolve, 50));
        }
        
        // 扫描完成，重置状态
        this.isScanning = false;
        
        console.log(`=== 扫描完成 ===`);
        console.log(`找到设备: ${foundDevices.length} 个`, foundDevices);
        
        // 显示最终结果
        if (onProgress) {
            if (this.scanCancelled) {
                onProgress(`扫描已取消。已扫描到 ${foundDevices.length} 个设备: ${foundDevices.join(', ')}`, 'warning');
            } else if (foundDevices.length > 0) {
                onProgress(`伺服电机扫描完成。找到 ${foundDevices.length} 个设备: ${foundDevices.join(', ')}`, 'success');
            } else {
                onProgress(`伺服电机扫描完成。未找到任何设备。`, 'warning');
            }
        }
        
        return foundDevices;
    }

    // ========== 静默实时监控功能 ==========

    // 开始实时监控扫描 - 静默模式
    startRealTimeScan(startId, endId, onStatusUpdate = null) {
        this.isScanning = true;
        this.currentScanId = startId;
        this.onStatusUpdate = onStatusUpdate;
        
        // 重置监控统计
        this.monitoringStats.activeDevices.clear();
        this.monitoringStats.totalUpdates = 0;
        this.monitoringStats.lastUpdateTime = Date.now();
        
        console.log('=== 开始静默实时监控扫描 ===');
        
        // 立即开始第一次扫描
        this.performSilentRealTimeScan(startId, endId);
        
        // 设置定时器，每2秒扫描一次
        this.scanInterval = setInterval(() => {
            if (this.isScanning) {
                this.performSilentRealTimeScan(startId, endId);
            }
        }, 2000);
        return true;
    }
    
    // 执行静默实时扫描 - 不显示进度，只更新完整设备状态
    async performSilentRealTimeScan(startId, endId) {
        console.log(`\n=== 静默扫描轮次: IDs ${startId}-${endId} ===`);
        
        for (let id = startId; id <= endId; id++) {
            if (!this.isScanning) break;
            
            try {
                console.log(`静默扫描设备 ID: ${id}`);
                
                // 使用PING指令检测设备在线状态
                const packet = this.buildPingPacket(id);
                const response = await this.sendDataWithCallback(id, 0x01, packet, 300);
                
                if (response && response.error === 0) {
                    console.log(`设备 ${id} 在线`);
                    this.monitoringStats.activeDevices.add(id);
                    
                    // 设备在线，读取完整详细状态
                    try {
                        const fullStatus = await this.scanFullDeviceStatus(id);
                        console.log(`设备 ${id} 完整状态:`, fullStatus);
                        
                        // 添加到数据历史
                        this.dataHistory.addDataPoint(id, fullStatus);
                        
                        // 智能调整监控频率
                        const newInterval = this.smartMonitor.adjustMonitoringFrequency(id, fullStatus);
                        
                        // 触发状态更新回调 - 传递完整状态信息
                        if (this.onStatusUpdate) {
                            this.onStatusUpdate(id, fullStatus, {
                                interval: newInterval,
                                history: this.dataHistory.getDeviceHistory(id),
                                stats: this.getMonitoringStats()
                            });
                        }
                        
                        // 更新监控统计
                        this.monitoringStats.totalUpdates++;
                        this.monitoringStats.lastUpdateTime = Date.now();
                        
                    } catch (statusError) {
                        console.log(`设备 ${id} 状态读取失败: ${statusError.message}`);
                        this.monitoringStats.activeDevices.delete(id);
                    }
                    
                } else {
                    console.log(`设备 ${id} 离线或无响应`);
                    this.monitoringStats.activeDevices.delete(id);
                }
                
            } catch (error) {
                console.log(`设备 ${id} 扫描错误: ${error.message}`);
                this.monitoringStats.activeDevices.delete(id);
            }
            
            // 使用智能监控推荐的延迟
            const delay = this.smartMonitor.getCurrentDelay(id);
            if (id < endId) {
                await new Promise(resolve => setTimeout(resolve, delay));
            }
        }
        
        console.log(`=== 静默扫描轮次完成 ===`);
    }
    
    // 扫描完整设备状态 - 修复设备型号和固件版本读取
    async scanFullDeviceStatus(deviceId) {
        console.log(`扫描设备 ${deviceId} 完整状态信息`);
        
        try {
            const fullStatus = {};
            
            // 1. 读取设备型号和固件版本（通过PING响应）- 修复解析
            try {
                const pingPacket = this.buildPingPacket(deviceId);
                const pingResponse = await this.sendDataWithCallback(deviceId, 0x01, pingPacket, 500);
                
                if (pingResponse && pingResponse.error === 0 && pingResponse.parameters.length >= 7) {
                    // 根据SIAR V1.0 CAN协议解析PING响应数据
                    // 参数结构:
                    // DATA0: 485_ID
                    // DATA1: CAN_ID  
                    // DATA2: MODEL_NUMBER(L) - 型号低字节
                    // DATA3: MODEL_NUMBER(H) - 型号高字节
                    // DATA4: MAJOR_FIRMWARE_VERSION - 主版本
                    // DATA5: MINOR_FIRMWARE_VERSION - 次版本
                    // DATA6: PATCH_FIRMWARE_VERSION - 修订版本
                    
                    console.log('PING响应参数:', pingResponse.parameters);
                    
                    // 正确解析设备型号：MODEL_NUMBER在DATA2和DATA3
                    const modelLow = pingResponse.parameters[2];  // DATA2: MODEL_NUMBER(L)
                    const modelHigh = pingResponse.parameters[3]; // DATA3: MODEL_NUMBER(H)
                    const model = (modelHigh << 8) | modelLow;
                    
                    // 固件版本在DATA4-DATA6
                    const majorVersion = pingResponse.parameters[4]; // DATA4: 主版本
                    const minorVersion = pingResponse.parameters[5]; // DATA5: 次版本
                    const patchVersion = pingResponse.parameters[6]; // DATA6: 修订版本
                    
                    fullStatus.model = model;
                    fullStatus.firmware = {
                        major: majorVersion,
                        minor: minorVersion,
                        patch: patchVersion,
                        full: `V${majorVersion}.${minorVersion}.${patchVersion}`,
                        simple: `V${majorVersion}.${minorVersion}`,
                        method: 'PING'
                    };
                    console.log(`设备型号: SIAR-${model}, 完整固件版本: ${fullStatus.firmware.full}`);
                } else {
                    console.warn('PING响应参数长度不足:', pingResponse?.parameters?.length);
                    throw new Error('PING响应数据不完整');
                }
            } catch (error) {
                console.warn(`PING方式读取设备信息失败: ${error.message}`);
                
                // PING失败则尝试寄存器方式
                try {
                    // 通过寄存器读取设备型号
                    const modelPacket = this.buildReadPacket(deviceId, 0, 2); // MODEL_NUMBER在地址0
                    const modelResponse = await this.sendDataWithCallback(deviceId, 0x02, modelPacket, 500);
                    
                    if (modelResponse && modelResponse.error === 0 && modelResponse.parameters.length >= 2) {
                        const modelLow = modelResponse.parameters[0];
                        const modelHigh = modelResponse.parameters[1];
                        fullStatus.model = (modelHigh << 8) | modelLow;
                    } else {
                        fullStatus.model = null;
                    }
                    
                    // 通过寄存器读取固件版本
                    const firmwareInfo = await this.readFirmwareVersion(deviceId);
                    fullStatus.firmware = firmwareInfo;
                    console.log(`通过寄存器读取设备信息: 型号=${fullStatus.model}, 固件=${firmwareInfo.full}`);
                    
                } catch (regError) {
                    console.warn(`寄存器方式读取设备信息也失败: ${regError.message}`);
                    fullStatus.model = null;
                    fullStatus.firmware = null;
                }
            }
            
            // 2. 读取错误状态
            try {
                const errorStatus = await this.readErrorStatus(deviceId);
                fullStatus.errorStatus = errorStatus;
                console.log(`错误状态: ${errorStatus.errorText}`);
            } catch (error) {
                console.warn(`读取错误状态失败: ${error.message}`);
                fullStatus.errorStatus = {
                    errorByte: 0,
                    errors: [],
                    hasError: false,
                    errorText: ' '
                };
            }
            
            // 3. 读取操作模式
            try {
                const operatingMode = await this.readOperatingMode(deviceId);
                fullStatus.operatingMode = operatingMode;
                console.log(`操作模式: ${operatingMode.name}`);
            } catch (error) {
                console.warn(`读取操作模式失败: ${error.message}`);
                fullStatus.operatingMode = {
                    value: -1,
                    name: ''
                };
            }
            
            // 4. 读取当前位置
            try {
                fullStatus.position = await this.readPosition(deviceId);
            } catch (error) {
                console.warn(`读取位置失败: ${error.message}`);
                fullStatus.position = null;
            }
            
            // 5. 读取当前速度
            try {
                fullStatus.velocity = await this.readVelocity(deviceId);
            } catch (error) {
                console.warn(`读取速度失败: ${error.message}`);
                fullStatus.velocity = null;
            }
            
            // 6. 读取当前电流
            try {
                fullStatus.current = await this.readCurrent(deviceId);
            } catch (error) {
                console.warn(`读取电流失败: ${error.message}`);
                fullStatus.current = null;
            }
            
            // 7. 读取电机温度
            try {
                fullStatus.temperature = await this.readTemperature(deviceId);
            } catch (error) {
                console.warn(`读取温度失败: ${error.message}`);
                fullStatus.temperature = null;
            }
            
            // 8. 读取输入电压
            try {
                fullStatus.voltage = await this.readVoltage(deviceId);
            } catch (error) {
                console.warn(`读取电压失败: ${error.message}`);
                fullStatus.voltage = null;
            }
            
            console.log('设备完整状态扫描完成:', fullStatus);
            return fullStatus;
                    
        } catch (error) {
            console.error(`扫描设备 ${deviceId} 完整状态失败:`, error);
            throw error;
        }
    }
    
    // 停止实时监控
    stopRealTimeScan() {
        this.isScanning = false;
        
        if (this.scanInterval) {
            clearInterval(this.scanInterval);
            this.scanInterval = null;
        }
        
        // 清空监控统计
        this.monitoringStats.activeDevices.clear();
        this.monitoringStats.totalUpdates = 0;
        
        console.log('=== 停止静默实时监控扫描 ===');
        return true;
    }

    // 获取监控统计信息
    getMonitoringStats() {
        const now = Date.now();
        const timeDiff = now - this.monitoringStats.lastUpdateTime;
        const updateRate = timeDiff > 0 ? Math.round(1000 / timeDiff * this.monitoringStats.activeDevices.size) : 0;
        
        return {
            activeDevices: this.monitoringStats.activeDevices.size,
            totalDevices: this.monitoringStats.activeDevices.size,
            totalUpdates: this.monitoringStats.totalUpdates,
            updateRate: updateRate,
            deviceList: Array.from(this.monitoringStats.activeDevices),
            averageInterval: this.smartMonitor.getAverageInterval()
        };
    }
    
    // 获取设备历史数据
    getDeviceHistory(deviceId) {
        return this.dataHistory.getDeviceHistory(deviceId);
    }
    
    // 获取所有设备历史
    getAllHistory() {
        return this.dataHistory.getAllHistory();
    }

    // ========== 错误状态和模式读取 ==========

    // 读取错误状态
    async readErrorStatus(deviceId) {
        console.log(`读取设备 ${deviceId} 错误状态`);
        
        const packet = this.buildReadPacket(deviceId, this.errorStatusAddress, 1);
        const response = await this.sendDataWithCallback(deviceId, 0x02, packet, 500);
        
        if (response && response.error === 0 && response.parameters.length >= 1) {
            const errorByte = response.parameters[0];
            const errors = [];
            
            // 解析错误位
            for (const [key, errorInfo] of Object.entries(this.errorBits)) {
                if (errorByte & (1 << errorInfo.bit)) {
                    errors.push(errorInfo.name);
                }
            }
            
            console.log(`错误状态: 0x${errorByte.toString(16)}, 错误列表:`, errors);
            
            return {
                errorByte: errorByte,
                errors: errors,
                hasError: errorByte !== 0,
                errorText: errors.length > 0 ? errors.join(', ') : '正常'
            };
        }
        throw new Error('读取错误状态失败');
    }

    // 读取当前操作模式
    async readOperatingMode(deviceId) {
        console.log(`读取设备 ${deviceId} 操作模式`);
        
        const packet = this.buildReadPacket(deviceId, this.operatingModeAddress, 1);
        const response = await this.sendDataWithCallback(deviceId, 0x02, packet, 500);
        
        if (response && response.error === 0 && response.parameters.length >= 1) {
            const modeValue = response.parameters[0];
            const modeName = this.modeNames[modeValue] || `未知模式(${modeValue})`;
            
            console.log(`当前操作模式: ${modeName} (${modeValue})`);
            
            return {
                value: modeValue,
                name: modeName
            };
        }
        throw new Error('读取操作模式失败');
    }

    // ========== 固件版本读取 ==========

    // 通过寄存器读取固件版本 - 修复地址
    async readFirmwareVersion(deviceId) {
        console.log(`读取设备 ${deviceId} 固件版本`);
        
        // 固件版本分布在地址4,5,6
        const packet = this.buildReadPacket(deviceId, 4, 3); // 从地址4读取3个字节
        const response = await this.sendDataWithCallback(deviceId, 0x02, packet, 500);
        
        if (response && response.error === 0 && response.parameters.length >= 3) {
            const majorVersion = response.parameters[0]; // 地址4: 主版本
            const minorVersion = response.parameters[1]; // 地址5: 次版本
            const patchVersion = response.parameters[2]; // 地址6: 修订版本
            
            const firmwareInfo = {
                major: majorVersion,
                minor: minorVersion,
                patch: patchVersion,
                full: `R${majorVersion}.${minorVersion}.${patchVersion}`,
                simple: `R${majorVersion}.${minorVersion}`,
                method: 'REGISTER'
            };
            
            console.log(`固件版本: ${firmwareInfo.full}`);
            return firmwareInfo;
        }
        throw new Error('读取固件版本失败');
    }

    // 单独读取固件版本的方法（供界面调用）- 修复解析
    async readFirmwareInfo(deviceId) {
        try {
            // 首先尝试PING方式
            const pingPacket = this.buildPingPacket(deviceId);
            const pingResponse = await this.sendDataWithCallback(deviceId, 0x01, pingPacket, 500);
            
            if (pingResponse && pingResponse.error === 0 && pingResponse.parameters.length >= 7) {
                // 正确解析固件版本
                const majorVersion = pingResponse.parameters[4]; // DATA4: 主版本
                const minorVersion = pingResponse.parameters[5]; // DATA5: 次版本
                const patchVersion = pingResponse.parameters[6]; // DATA6: 修订版本
                
                return {
                    major: majorVersion,
                    minor: minorVersion,
                    patch: patchVersion,
                    full: `V${majorVersion}.${minorVersion}.${patchVersion}`,
                    simple: `V${majorVersion}.${minorVersion}`,
                    method: 'PING'
                };
            } else {
                throw new Error('PING响应数据不完整');
            }
        } catch (error) {
            console.warn(`PING方式读取固件版本失败: ${error.message}`);
            
            // PING失败则尝试寄存器方式
            try {
                return await this.readFirmwareVersion(deviceId);
            } catch (regError) {
                console.warn(`寄存器方式读取固件版本也失败: ${regError.message}`);
                throw new Error('无法读取固件版本信息');
            }
        }
    }

    // ========== 原有功能方法 ==========

    // 重启设备
    async rebootDevice(deviceId) {
        console.log(`重启设备 ${deviceId}`);
        
        const packet = this.buildRebootPacket(deviceId);
        const response = await this.sendDataWithCallback(deviceId, 0x08, packet, 2000);
        
        if (response && response.error === 0) {
            console.log('设备重启命令发送成功');
            return true;
        }
        throw new Error('重启设备失败');
    }

    // 恢复出厂设置
    async resetToFactory(deviceId, resetMode = 0x01) {
        console.log(`恢复设备 ${deviceId} 出厂设置`);
        
        const packet = this.buildResetPacket(deviceId, resetMode);
        const response = await this.sendDataWithCallback(deviceId, 0x06, packet, 2000);
        
        if (response && response.error === 0) {
            console.log('恢复出厂设置命令发送成功');
            return true;
        }
        throw new Error('恢复出厂设置失败');
    }

    // 读取当前电流
    async readCurrent(deviceId) {
        console.log(`读取设备 ${deviceId} 当前电流`);
        
        const packet = this.buildReadPacket(deviceId, this.presentCurrentAddress, 2);
        const response = await this.sendDataWithCallback(deviceId, 0x02, packet, 500);
        
        if (response && response.error === 0 && response.parameters.length >= 2) {
            let current = (response.parameters[1] << 8) | response.parameters[0];
            // 转换为有符号数（如果电流可能是负数）
            if (current > 32767) {
                current = current - 65536;
            }
            console.log(`当前电流: ${current} mA`);
            return current;
        }
        throw new Error('读取电流失败');
    }

    // 读取电机温度 
    async readTemperature(deviceId) {
        console.log(`读取设备 ${deviceId} 温度`);
        
        const packet = this.buildReadPacket(deviceId, this.presentTemperatureAddress, 1);
        const response = await this.sendDataWithCallback(deviceId, 0x02, packet, 500);
        
        if (response && response.error === 0 && response.parameters.length >= 1) {
            const temperature = response.parameters[0];
            console.log(`电机温度: ${temperature}°C`);
            return temperature;
        }
        throw new Error('读取温度失败');
    }

    // 读取输入电压 
    async readVoltage(deviceId) {
        console.log(`读取设备 ${deviceId} 输入电压`);
        
        const packet = this.buildReadPacket(deviceId, this.presentVoltageAddress, 2);
        const response = await this.sendDataWithCallback(deviceId, 0x02, packet, 500);
        
        if (response && response.error === 0 && response.parameters.length >= 2) {
            const voltage = ((response.parameters[1] << 8) | response.parameters[0]) / 100.0; // 单位是0.01V
            console.log(`输入电压: ${voltage.toFixed(2)} V`);
            return voltage;
        }
        throw new Error('读取电压失败');
    }

    // 扫描设备状态 - 读取多个参数
    async scanDeviceStatus(deviceId) {
        console.log(`扫描设备 ${deviceId} 状态信息`);
        
        try {
            const status = {};
            
            // 读取错误状态
            try {
                status.errorStatus = await this.readErrorStatus(deviceId);
            } catch (error) {
                console.warn(`读取错误状态失败: ${error.message}`);
                status.errorStatus = {
                    errorByte: 0,
                    errors: [],
                    hasError: false,
                    errorText: '读取失败'
                };
            }
            
            // 读取操作模式
            try {
                status.operatingMode = await this.readOperatingMode(deviceId);
            } catch (error) {
                console.warn(`读取操作模式失败: ${error.message}`);
                status.operatingMode = {
                    value: -1,
                    name: '读取失败'
                };
            }
            
            // 读取固件版本
            try {
                status.firmware = await this.readFirmwareInfo(deviceId);
            } catch (error) {
                console.warn(`读取固件版本失败: ${error.message}`);
                status.firmware = null;
            }
            
            // 读取速度
            try {
                status.velocity = await this.readVelocity(deviceId);
            } catch (error) {
                console.warn(`读取速度失败: ${error.message}`);
                status.velocity = null;
            }
            
            // 读取电流
            try {
                status.current = await this.readCurrent(deviceId);
            } catch (error) {
                console.warn(`读取电流失败: ${error.message}`);
                status.current = null;
            }
            
            // 读取温度
            try {
                status.temperature = await this.readTemperature(deviceId);
            } catch (error) {
                console.warn(`读取温度失败: ${error.message}`);
                status.temperature = null;
            }
            
            // 读取电压
            try {
                status.voltage = await this.readVoltage(deviceId);
            } catch (error) {
                console.warn(`读取电压失败: ${error.message}`);
                status.voltage = null;
            }
            
            // 读取位置
            try {
                status.position = await this.readPosition(deviceId);
            } catch (error) {
                console.warn(`读取位置失败: ${error.message}`);
                status.position = null;
            }
            
            console.log('设备状态扫描完成:', status);
            return status;
            
        } catch (error) {
            console.error(`扫描设备 ${deviceId} 状态失败:`, error);
            throw error;
        }
    }

    // 设置控制模式
    async setControlMode(deviceId, mode) {
        if (!this.controlModes[mode]) {
            throw new Error(`不支持的控制模式: ${mode}`);
        }
        
        console.log(`设置设备 ${deviceId} 控制模式: ${this.controlModes[mode].name} (值: ${mode})`);
        
        const data = [mode];
        const packet = this.buildWritePacket(deviceId, this.controlModeAddress, data);
        const response = await this.sendDataWithCallback(deviceId, 0x03, packet, 500);
        
        if (response && response.error === 0) {
            console.log(`控制模式设置成功: ${this.controlModes[mode].name}`);
            return true;
        }
        throw new Error('设置控制模式失败');
    }

    // 启用扭矩
    async enableTorque(deviceId) {
        console.log(`启用设备 ${deviceId} 扭矩`);
        
        const data = [0x01]; // 启用扭矩
        const packet = this.buildWritePacket(deviceId, this.torqueEnableAddress, data);
        const response = await this.sendDataWithCallback(deviceId, 0x03, packet, 500);
        
        if (response && response.error === 0) {
            console.log('扭矩启用成功');
            return true;
        }
        throw new Error('启用扭矩失败');
    }

    // 设置目标位置
    async setGoalPosition(deviceId, position) {
        console.log(`设置设备 ${deviceId} 目标位置: ${position}`);
        
        const data = [
            position & 0xFF,
            (position >> 8) & 0xFF,
            (position >> 16) & 0xFF,
            (position >> 24) & 0xFF
        ];
        
        const packet = this.buildWritePacket(deviceId, this.goalPositionAddress, data);
        const response = await this.sendDataWithCallback(deviceId, 0x03, packet, 500);
        
        if (response && response.error === 0) {
            console.log('目标位置设置成功');
            return true;
        }
        throw new Error('设置目标位置失败');
    }

    // 设置目标速度
    async setGoalVelocity(deviceId, velocity) {
        console.log(`设置设备 ${deviceId} 目标速度: ${velocity}`);
        
        const data = [
            velocity & 0xFF,
            (velocity >> 8) & 0xFF,
            (velocity >> 16) & 0xFF,
            (velocity >> 24) & 0xFF
        ];
        
        const packet = this.buildWritePacket(deviceId, this.goalVelocityAddress, data);
        const response = await this.sendDataWithCallback(deviceId, 0x03, packet, 500);
        
        if (response && response.error === 0) {
            console.log('目标速度设置成功');
            return true;
        }
        throw new Error('设置目标速度失败');
    }

    // ========== 电流控制功能 ==========

    // 设置目标电流
    async setGoalCurrent(deviceId, current) {
        console.log(`设置设备 ${deviceId} 目标电流: ${current}`);
        
        // 电流值转换为有符号16位整数（单位：0.01A）
        const currentValue = Math.max(-32768, Math.min(32767, current));
        
        const data = [
            currentValue & 0xFF,
            (currentValue >> 8) & 0xFF
        ];
        
        const packet = this.buildWritePacket(deviceId, this.goalCurrentAddress, data);
        const response = await this.sendDataWithCallback(deviceId, 0x03, packet, 500);
        
        if (response && response.error === 0) {
            console.log('目标电流设置成功');
            return true;
        }
        throw new Error('设置目标电流失败');
    }

    // 读取目标电流
    async readGoalCurrent(deviceId) {
        console.log(`读取设备 ${deviceId} 目标电流`);
        
        const packet = this.buildReadPacket(deviceId, this.goalCurrentAddress, 2);
        const response = await this.sendDataWithCallback(deviceId, 0x02, packet, 500);
        
        if (response && response.error === 0 && response.parameters.length >= 2) {
            let current = (response.parameters[1] << 8) | response.parameters[0];
            // 转换为有符号数
            if (current > 32767) {
                current = current - 65536;
            }
            console.log(`目标电流: ${current} (0.01A)`);
            return current;
        }
        throw new Error('读取目标电流失败');
    }

    // 完整电流控制流程
    async setCurrentControl(deviceId, current) {
        try {
            console.log(`开始设置电流控制: 设备ID=${deviceId}, 电流=${current}`);
            
            // 第1步：设置控制模式为电流模式
            console.log('第1步: 设置控制模式为电流模式');
            await this.setControlMode(deviceId, 0); // 0 = 电流模式
            
            // 第2步：启用扭矩
            console.log('第2步: 启用扭矩');
            await this.enableTorque(deviceId);
            
            // 第3步：设置目标电流
            console.log('第3步: 设置目标电流');
            await this.setGoalCurrent(deviceId, current);
            
            console.log('电流控制设置完成');
            return true;
            
        } catch (error) {
            console.error('电流控制设置失败:', error);
            throw error;
        }
    }

    // 完整位置控制流程
    async setPositionControl(deviceId, position) {
        try {
            console.log(`开始设置位置控制: 设备ID=${deviceId}, 位置=${position}`);
            
            // 第1步：设置控制模式为位置模式
            console.log('第1步: 设置控制模式为位置模式');
            await this.setControlMode(deviceId, 3); // 3 = 位置模式
            
            // 第2步：启用扭矩
            console.log('第2步: 启用扭矩');
            await this.enableTorque(deviceId);
            
            // 第3步：设置目标位置
            console.log('第3步: 设置目标位置');
            await this.setGoalPosition(deviceId, position);
            
            console.log('位置控制设置完成');
            return true;
            
        } catch (error) {
            console.error('位置控制设置失败:', error);
            throw error;
        }
    }

    // 速度控制流程
    async setVelocityControl(deviceId, velocity) {
        try {
            console.log(`开始设置速度控制: 设备ID=${deviceId}, 速度=${velocity}`);
            
            // 第1步：设置控制模式为速度模式
            console.log('第1步: 设置控制模式为速度模式');
            await this.setControlMode(deviceId, 1); // 1 = 速度模式
            
            // 第2步：启用扭矩
            console.log('第2步: 启用扭矩');
            await this.enableTorque(deviceId);
            
            // 第3步：设置目标速度
            console.log('第3步: 设置目标速度');
            await this.setGoalVelocity(deviceId, velocity);
            
            console.log('速度控制设置完成');
            return true;
            
        } catch (error) {
            console.error('速度控制设置失败:', error);
            throw error;
        }
    }

    // 读取当前控制模式
    async readControlMode(deviceId) {
        console.log(`读取设备 ${deviceId} 控制模式`);
        
        const packet = this.buildReadPacket(deviceId, this.controlModeAddress, 1);
        const response = await this.sendDataWithCallback(deviceId, 0x02, packet, 500);
        
        if (response && response.error === 0 && response.parameters.length >= 1) {
            const modeValue = response.parameters[0];
            const modeInfo = this.controlModes[modeValue];
            
            if (modeInfo) {
                console.log(`当前控制模式: ${modeInfo.name} (${modeValue})`);
                return { value: modeValue, name: modeInfo.name };
            } else {
                console.warn(`未知的控制模式值: ${modeValue}`);
                return { value: modeValue, name: '未知模式' };
            }
        }
        throw new Error('读取控制模式失败');
    }

    // 读取扭矩状态
    async readTorqueStatus(deviceId) {
        console.log(`读取设备 ${deviceId} 扭矩状态`);
        
        const packet = this.buildReadPacket(deviceId, this.torqueEnableAddress, 1);
        const response = await this.sendDataWithCallback(deviceId, 0x02, packet, 500);
        
        if (response && response.error === 0 && response.parameters.length >= 1) {
            const torqueStatus = response.parameters[0];
            console.log(`扭矩状态: ${torqueStatus === 1 ? '启用' : '禁用'}`);
            return torqueStatus === 1;
        }
        throw new Error('读取扭矩状态失败');
    }

    // 读取当前位置
    async readPosition(deviceId) {
        const packet = this.buildReadPacket(deviceId, this.presentPositionAddress, 4);
        const response = await this.sendDataWithCallback(deviceId, 0x02, packet, 500);
        
        if (response && response.error === 0 && response.parameters.length >= 4) {
            const position = (response.parameters[3] << 24) | 
                           (response.parameters[2] << 16) | 
                           (response.parameters[1] << 8) | 
                           response.parameters[0];
            console.log(`当前位置: ${position}`);
            return position;
        }
        throw new Error('读取位置失败');
    }

    // 读取当前速度
    async readVelocity(deviceId) {
        const packet = this.buildReadPacket(deviceId, this.presentVelocityAddress, 4);
        const response = await this.sendDataWithCallback(deviceId, 0x02, packet, 500);
        
        if (response && response.error === 0 && response.parameters.length >= 4) {
            const velocity = (response.parameters[3] << 24) | 
                           (response.parameters[2] << 16) | 
                           (response.parameters[1] << 8) | 
                           response.parameters[0];
            console.log(`当前速度: ${velocity}`);
            return velocity;
        }
        throw new Error('读取速度失败');
    }

    // 读取目标速度
    async readGoalVelocity(deviceId) {
        console.log(`读取设备 ${deviceId} 目标速度`);
        
        const packet = this.buildReadPacket(deviceId, this.goalVelocityAddress, 4);
        const response = await this.sendDataWithCallback(deviceId, 0x02, packet, 500);
        
        if (response && response.error === 0 && response.parameters.length >= 4) {
            const velocity = (response.parameters[3] << 24) | 
                           (response.parameters[2] << 16) | 
                           (response.parameters[1] << 8) | 
                           response.parameters[0];
            console.log(`目标速度: ${velocity}`);
            return velocity;
        }
        throw new Error('读取目标速度失败');
    }

    // 带重试的读取波特率
    async readBaudrateWithRetry(deviceId, maxRetries = 3) {
        for (let attempt = 1; attempt <= maxRetries; attempt++) {
            try {
                console.log(`读取波特率尝试 ${attempt}/${maxRetries}`);
                const timeout = attempt === 1 ? 2000 : 800;
                const packet = this.buildReadPacket(deviceId, this.baudrateAddress, 1);
                const response = await this.sendDataWithCallback(deviceId, 0x02, packet, timeout);
                
                if (response && response.error === 0 && response.parameters.length >= 1) {
                    const baudrateValue = response.parameters[0];
                    console.log(`第 ${attempt} 次尝试成功，波特率值: ${baudrateValue}`);
                    
                    // 根据协议文档映射波特率值
                    switch (baudrateValue) {
                        case 0:
                            return { value: 0, baudrate: 9600, text: '9600 bps' };
                        case 1:
                            return { value: 1, baudrate: 57600, text: '57600 bps' };
                        case 2:
                            return { value: 2, baudrate: 115200, text: '115200 bps' };
                        case 3:
                            return { value: 3, baudrate: 1000000, text: '1 Mbps' };
                        case 4:
                            return { value: 4, baudrate: 2000000, text: '2 Mbps' };
						case 5:
						    return { value: 5, baudrate: 3000000, text: '3 Mbps' };
						case 6:
						    return { value: 6, baudrate: 4000000, text: '4 Mbps' };
						case 7:
						    return { value: 7, baudrate: 6000000, text: '6 Mbps' };
                        default:
                            console.warn(`未知的波特率值: ${baudrateValue}`);
                            return { value: baudrateValue, baudrate: null, text: '未知' };
                    }
                }
            } catch (error) {
                console.log(`第 ${attempt} 次尝试失败: ${error.message}`);
                if (attempt < maxRetries) {
                    console.log('等待100ms后重试...');
                    await new Promise(resolve => setTimeout(resolve, 100));
                }
            }
        }
        throw new Error(`读取波特率失败，已尝试 ${maxRetries} 次`);
    }

    // 设置波特率
    async setBaudrate(deviceId, baudrateValue) {
        if (baudrateValue < 0 || baudrateValue > 7) {
            throw new Error('波特率值必须在0-7范围内');
        }
        
        const data = [baudrateValue];
        const packet = this.buildWritePacket(deviceId, this.baudrateAddress, data);
        const response = await this.sendDataWithCallback(deviceId, 0x03, packet, 1000);
        
        if (response && response.error === 0) {
            let baudrate, text;
            switch (baudrateValue) {
                case 0:
                    baudrate = 9600;
                    text = '9600 bps';
                    break;
                case 1:
                    baudrate = 57600;
                    text = '57600 bps';
                    break;
                case 2:
                    baudrate = 115200;
                    text = '115200 bps';
                    break;
                case 3:
                    baudrate = 1000000;
                    text = '1 Mbps';
                    break;
                case 4:
                    baudrate = 2000000;
                    text = '2 Mbps';
                    break;
				case 5:
				    baudrate = 3000000;
					text = '3 Mbps';
					break;
				case 6:
				    baudrate = 4000000;
					text = '4 Mbps';
					break;
				case 7:
				    baudrate = 6000000;
					text = '6 Mbps';
					break;
            }
            return { value: baudrateValue, baudrate, text };
        }
        throw new Error('设置波特率失败');
    }

    // 禁用扭矩
    async disableTorque(deviceId) {
        const data = [0x00]; // 禁用扭矩
        const packet = this.buildWritePacket(deviceId, this.torqueEnableAddress, data);
        const response = await this.sendDataWithCallback(deviceId, 0x03, packet, 500);
        
        if (response && response.error === 0) {
            return true;
        }
        throw new Error('禁用扭矩失败');
    }

    // 更改设备ID
    async changeDeviceId(deviceId, newId) {
        if (newId < 1 || newId > 252) {
            throw new Error('设备ID必须在1-252范围内');
        }
        
        const data = [newId];
        const packet = this.buildWritePacket(deviceId, this.deviceIdAddress, data);
        const response = await this.sendDataWithCallback(deviceId, 0x03, packet, 1000);
        
        if (response && response.error === 0) {
            return true;
        }
        throw new Error('更改设备ID失败');
    }

    // ========== 寄存器操作方法 ==========

    // 读取寄存器
    async readRegister(deviceId, address, length) {
        console.log(`读取设备 ${deviceId} 寄存器: 地址=0x${address.toString(16)}, 长度=${length}`);
        
        const packet = this.buildReadPacket(deviceId, address, length);
        const response = await this.sendDataWithCallback(deviceId, 0x02, packet, 500);
        
        if (response && response.error === 0) {
            let value = 0;
            
            // 根据长度解析返回值
            for (let i = 0; i < response.parameters.length; i++) {
                value |= response.parameters[i] << (8 * i);
            }
            
            console.log(`寄存器读取成功: 地址=0x${address.toString(16)}, 值=${value} (0x${value.toString(16)})`);
            return {
                success: true,
                value: value,
                hexValue: '0x' + value.toString(16).toUpperCase(),
                bytes: response.parameters
            };
        }
        throw new Error(`读取寄存器失败，错误码: ${response ? response.error : '无响应'}`);
    }

    // 写入寄存器
    async writeRegister(deviceId, address, value, length) {
        console.log(`写入设备 ${deviceId} 寄存器: 地址=0x${address.toString(16)}, 值=${value}, 长度=${length}`);
        
        // 将值转换为字节数组
        const data = [];
        for (let i = 0; i < length; i++) {
            data.push((value >> (8 * i)) & 0xFF);
        }
        
        const packet = this.buildWritePacket(deviceId, address, data);
        const response = await this.sendDataWithCallback(deviceId, 0x03, packet, 500);
        
        if (response && response.error === 0) {
            console.log(`寄存器写入成功: 地址=0x${address.toString(16)}, 值=${value}`);
            return {
                success: true,
                message: '写入成功'
            };
        }
        throw new Error(`写入寄存器失败，错误码: ${response ? response.error : '无响应'}`);
    }
}

// 智能监控类
class SmartMonitor {
    constructor() {
        this.monitoringIntervals = new Map(); // 设备ID -> 监控间隔
        this.activeDevices = new Set(); // 活跃设备集合
        this.deviceStatus = new Map(); // 设备ID -> 最后状态
    }
    
    // 动态调整监控频率
    adjustMonitoringFrequency(deviceId, status) {
        // 保存设备状态
        this.deviceStatus.set(deviceId, status);
        this.activeDevices.add(deviceId);
        
        let interval;
        
        if (status.errorStatus && status.errorStatus.hasError) {
            // 异常状态：加快监控频率
            interval = 1000; // 1秒
        } else if (status.temperature > 70) {
            // 高温状态：加快监控
            interval = 1000;
        } else if (status.velocity > 0 || (status.current && Math.abs(status.current) > 100)) {
            // 运行状态：正常频率
            interval = 2000; // 2秒
        } else {
            // 空闲状态：降低频率
            interval = 5000; // 5秒
        }
        
        this.monitoringIntervals.set(deviceId, interval);
        return interval;
    }
    
    // 获取当前延迟
    getCurrentDelay(deviceId) {
        return this.monitoringIntervals.get(deviceId) || 50; // 默认50ms
    }
    
    // 获取设备状态
    getDeviceStatus(deviceId) {
        return this.deviceStatus.get(deviceId);
    }
    
    // 获取平均监控间隔
    getAverageInterval() {
        if (this.monitoringIntervals.size === 0) return 2000;
        
        let total = 0;
        for (const interval of this.monitoringIntervals.values()) {
            total += interval;
        }
        return Math.round(total / this.monitoringIntervals.size);
    }
    
    // 获取所有活跃设备
    getActiveDevices() {
        return Array.from(this.activeDevices);
    }
    
    // 清除设备状态
    clearDevice(deviceId) {
        this.activeDevices.delete(deviceId);
        this.monitoringIntervals.delete(deviceId);
        this.deviceStatus.delete(deviceId);
    }
    
    // 清除所有设备
    clearAll() {
        this.activeDevices.clear();
        this.monitoringIntervals.clear();
        this.deviceStatus.clear();
    }
}

// 数据历史记录类
class DataHistory {
    constructor(maxPoints = 50) {
        this.history = new Map(); // deviceId -> {position: [], velocity: [], current: []}
        this.maxPoints = maxPoints;
        this.timestamps = new Map(); // deviceId -> 时间戳数组
    }
    
    addDataPoint(deviceId, fullStatus) {
        if (!this.history.has(deviceId)) {
            this.history.set(deviceId, {
                position: [], velocity: [], current: [],
                temperature: [], voltage: [], mode: [], error: []
            });
            this.timestamps.set(deviceId, []);
        }
        
        const deviceHistory = this.history.get(deviceId);
        const timestamps = this.timestamps.get(deviceId);
        
        // 添加时间戳
        const now = new Date();
        timestamps.push(now);
        if (timestamps.length > this.maxPoints) {
            timestamps.shift();
        }
        
        // 添加数据点
        this.addToArray(deviceHistory.position, fullStatus.position);
        this.addToArray(deviceHistory.velocity, fullStatus.velocity);
        this.addToArray(deviceHistory.current, fullStatus.current);
        this.addToArray(deviceHistory.temperature, fullStatus.temperature);
        this.addToArray(deviceHistory.voltage, fullStatus.voltage);
        
        // 添加模式和错误状态
        if (fullStatus.operatingMode) {
            this.addToArray(deviceHistory.mode, fullStatus.operatingMode.value);
        }
        if (fullStatus.errorStatus) {
            this.addToArray(deviceHistory.error, fullStatus.errorStatus.errorByte);
        }
    }
    
    addToArray(arr, value) {
        if (value !== null && value !== undefined) {
            arr.push(value);
            if (arr.length > this.maxPoints) {
                arr.shift();
            }
        }
    }
    
    // 获取设备历史数据
    getDeviceHistory(deviceId) {
        const history = this.history.get(deviceId);
        const timestamps = this.timestamps.get(deviceId);
        
        if (!history || !timestamps) {
            return null;
        }
        
        return {
            timestamps: [...timestamps],
            position: [...history.position],
            velocity: [...history.velocity],
            current: [...history.current],
            temperature: [...history.temperature],
            voltage: [...history.voltage],
            mode: [...history.mode],
            error: [...history.error],
            dataPoints: history.position.length
        };
    }
    
    // 获取所有设备历史
    getAllHistory() {
        const result = {};
        for (const [deviceId, history] of this.history.entries()) {
            result[deviceId] = this.getDeviceHistory(deviceId);
        }
        return result;
    }
    
    // 清除设备历史
    clearDeviceHistory(deviceId) {
        this.history.delete(deviceId);
        this.timestamps.delete(deviceId);
    }
    
    // 清除所有历史
    clearAllHistory() {
        this.history.clear();
        this.timestamps.clear();
    }
    
    // 获取历史统计
    getHistoryStats() {
        return {
            totalDevices: this.history.size,
            totalDataPoints: Array.from(this.history.values()).reduce((sum, deviceHistory) => 
                sum + deviceHistory.position.length, 0),
            maxDataPoints: this.maxPoints
        };
    }
}

// 设备管理器类
class DeviceManager {
    constructor() {
        this.foundDevices = new Set();
        this.selectedDevice = null;
        this.onDeviceChange = null;
    }
    
    // 添加找到的设备
    addDevice(deviceId) {
        this.foundDevices.add(deviceId);
        this.updateDeviceSelector();
        
        // 如果还没有选择设备，自动选择第一个
        if (!this.selectedDevice && this.foundDevices.size > 0) {
            this.selectDevice(Array.from(this.foundDevices)[0]);
        }
    }
    
    // 移除设备
    removeDevice(deviceId) {
        this.foundDevices.delete(deviceId);
        this.updateDeviceSelector();
        
        // 如果当前选择的设备被移除，清空选择
        if (this.selectedDevice === deviceId) {
            this.selectedDevice = null;
            if (this.onDeviceChange) {
                this.onDeviceChange(null);
            }
        }
    }
    
    // 选择设备
    selectDevice(deviceId) {
        if (this.foundDevices.has(deviceId)) {
            this.selectedDevice = deviceId;
            this.updateDeviceSelector();
            
            if (this.onDeviceChange) {
                this.onDeviceChange(deviceId);
            }
            return true;
        }
        return false;
    }
    
    // 更改设备ID
    changeDeviceId(oldId, newId) {
        console.log(`设备管理器: 更改设备ID ${oldId} -> ${newId}`);
        
        // 如果旧设备ID存在，移除它
        if (this.foundDevices.has(oldId)) {
            this.foundDevices.delete(oldId);
        }
        
        // 添加新设备ID
        this.foundDevices.add(newId);
        
        // 如果之前选择的是旧设备，更新选择
        if (this.selectedDevice === oldId) {
            this.selectedDevice = newId;
        }
        
        // 更新设备选择器
        this.updateDeviceSelector();
        
        console.log(`设备管理器: 设备ID更改完成，当前设备: ${Array.from(this.foundDevices)}`);
        
        // 触发设备变更回调
        if (this.onDeviceChange) {
            this.onDeviceChange(this.selectedDevice);
        }
        
        return true;
    }
    
    // 更新设备选择器UI
    updateDeviceSelector() {
        const selector = document.getElementById('deviceSelector');
        
        if (!selector) return;
        
        // 保存当前选中的设备
        const currentSelection = selector.value;
        
        // 清空选项
        selector.innerHTML = '<option value="">-- 请选择设备 --</option>';
        
        // 添加找到的设备
        const sortedDevices = Array.from(this.foundDevices).sort((a, b) => a - b);
        sortedDevices.forEach(deviceId => {
            const option = document.createElement('option');
            option.value = deviceId;
            option.textContent = `设备 ${deviceId}`;
            if (deviceId === this.selectedDevice) {
                option.selected = true;
            }
            selector.appendChild(option);
        });
    }
    
    // 获取当前选择的设备
    getSelectedDevice() {
        return this.selectedDevice;
    }
    
    // 获取所有找到的设备
    getAllDevices() {
        return Array.from(this.foundDevices);
    }
    
    // 清空设备列表
    clearDevices() {
        this.foundDevices.clear();
        this.selectedDevice = null;
        this.updateDeviceSelector();
        
        if (this.onDeviceChange) {
            this.onDeviceChange(null);
        }
    }
}

// 界面控制逻辑
document.addEventListener('DOMContentLoaded', function() {
    const controller = new SIARController();
    const deviceManager = new DeviceManager();
    let isConnected = false;

    // DOM元素
    const connectBtn = document.getElementById('connectBtn');
    const disconnectBtn = document.getElementById('disconnectBtn');
    const scanBtn = document.getElementById('scanBtn');
    const stopScanBtn = document.getElementById('stopScanBtn');
    const changeIdBtn = document.getElementById('changeIdBtn');
    const readBaudrateBtn = document.getElementById('readBaudrateBtn');
    const setBaudrateBtn = document.getElementById('setBaudrateBtn');
    const readPositionBtn = document.getElementById('readPositionBtn');
    const setPositionBtn = document.getElementById('setPositionBtn');
    const readVelocityBtn = document.getElementById('readVelocityBtn');
    const setVelocityBtn = document.getElementById('setVelocityBtn');
    const readCurrentBtn = document.getElementById('readCurrentBtn');
    const setCurrentBtn = document.getElementById('setCurrentBtn');
    const enableTorqueBtn = document.getElementById('enableTorqueBtn');
    const disableTorqueBtn = document.getElementById('disableTorqueBtn');
    const rebootBtn = document.getElementById('rebootBtn');
    const resetBtn = document.getElementById('resetBtn');
    
    // 控制模式相关按钮
    const readControlModeBtn = document.getElementById('readControlModeBtn');
    const setControlModeBtn = document.getElementById('setControlModeBtn');
    
    // 寄存器操作相关按钮
    const readRegisterBtn = document.getElementById('readRegisterBtn');
    const writeRegisterBtn = document.getElementById('writeRegisterBtn');
    
    // 设备选择相关元素
    const refreshDevicesBtn = document.getElementById('refreshDevicesBtn');

    // 位置控制相关元素
    const positionSlider = document.getElementById('positionSlider');
    const positionInput = document.getElementById('positionInput');
    const positionAngleValue = document.getElementById('positionAngleValue');

    // 校准相关按钮
    const calibrateBtn = document.getElementById('calibrateBtn');
    const saveZeroBtn = document.getElementById('saveZeroBtn');
    const readCalibrationBtn = document.getElementById('readCalibrationBtn');
    const calibrationResultValue = document.getElementById('calibrationResultValue');

    const statusText = document.getElementById('statusText');
    const statusIndicator = document.querySelector('.status-indicator');
    const scanResult = document.getElementById('scanResult');
    const monitorOutput = document.getElementById('monitorOutput');
    const clearMonitorBtn = document.getElementById('clearMonitorBtn');

    // 位置值转角度值函数
    function positionToAngle(position) {
        return (position / 16384 * 360).toFixed(1);
    }

    // 角度值转位置值函数
    function angleToPosition(angle) {
        return Math.round(angle / 360 * 16384);
    }

    // 更新角度显示
    function updateAngleDisplay(position) {
        const angle = positionToAngle(position);
        if (positionAngleValue) {
            positionAngleValue.textContent = `${angle}°`;
        }
    }

    // 实时设置位置函数（防抖处理）
    let positionTimeout = null;
    function realTimeSetPosition(position) {
        const deviceId = deviceManager.getSelectedDevice();
        if (!deviceId) return;
        
        // 检查连接状态
        if (!isConnected) {
            addLog('错误: 设备未连接，请先连接设备', 'error');
            return;
        }
        
        // 清除之前的定时器
        if (positionTimeout) {
            clearTimeout(positionTimeout);
        }
        
        // 设置新的定时器（防抖，延迟200ms执行）
        positionTimeout = setTimeout(async () => {
            try {
                // 使用实时位置控制方法，不等待完整响应
                const success = await controller.setRealTimePosition(deviceId, position);
                if (success) {
                    const angle = positionToAngle(position);
                    addLog(`设备 ${deviceId} 位置已实时设置为: ${position} (${angle}°)`, 'success');
                } else {
                    addLog(`实时设置位置可能失败`, 'warning');
                }
            } catch (error) {
                addLog(`实时设置位置失败: ${error.message}`, 'error');
            }
        }, 200);
    }

    // 初始化位置控制滑块
    function initializePositionSlider() {
        if (positionSlider && positionInput) {
            // 更新滑动条进度显示
            function updateSliderProgress() {
                const value = parseInt(positionSlider.value);
                const min = parseInt(positionSlider.min);
                const max = parseInt(positionSlider.max);
                const progress = ((value - min) / (max - min)) * 100;
                positionSlider.style.setProperty('--slider-progress', progress + '%');
            }
    
            // 初始化进度
            updateSliderProgress();
    
            // 滑块变化时更新输入框、角度显示和进度
            positionSlider.addEventListener('input', function() {
                const position = parseInt(this.value);
                positionInput.value = position;
                updateAngleDisplay(position);
                updateSliderProgress();
                
                // 实时设置位置（不需要点击设置按钮）
                realTimeSetPosition(position);
            });
            
            // 输入框变化时更新滑块、角度显示和进度
            positionInput.addEventListener('input', function() {
                let position = parseInt(this.value);
                
                // 限制范围
                if (position < 0) position = 0;
                if (position > 16384) position = 16384;
                
                if (positionSlider) {
                    positionSlider.value = position;
                }
                positionInput.value = position;
                updateAngleDisplay(position);
                updateSliderProgress();
                
                // 实时设置位置
                realTimeSetPosition(position);
            });
            
            // 初始化角度显示
            updateAngleDisplay(parseInt(positionInput.value));
        }
    }

    // 设置设备变更回调
    deviceManager.onDeviceChange = (deviceId) => {
        if (deviceId) {
            console.log(`切换到设备 ${deviceId}`);
            addLog(`已选择设备 ${deviceId} 进行监控和控制`, 'success');
            
            // 更新当前ID输入框
            const currentIdInput = document.getElementById('currentId');
            if (currentIdInput) {
                currentIdInput.value = deviceId;
            }
            
            // 立即读取选中设备的状态（仅在连接状态下）
            if (isConnected) {
                readSelectedDeviceStatus(deviceId);
            }
        } else {
            console.log('未选择设备');
            addLog('未选择设备，请先扫描并选择设备', 'warning');
        }
    };

    // 读取选中设备状态的函数
    async function readSelectedDeviceStatus(deviceId) {
        try {
            console.log(`读取设备 ${deviceId} 的完整状态`);
            
            const fullStatus = await controller.scanFullDeviceStatus(deviceId);
            updateFullStatusDisplay(deviceId, fullStatus);
            
            addLog(`设备 ${deviceId} 状态更新完成`, 'success');
        } catch (error) {
            console.error(`读取设备 ${deviceId} 状态失败:`, error);
            addLog(`读取设备 ${deviceId} 状态失败: ${error.message}`, 'error');
        }
    }

    // 智能设备状态恢复
    async function recoverDeviceState(deviceId) {
        if (!deviceId || !controller.isConnected) return false;
        
        try {
            addLog(`尝试恢复设备 ${deviceId} 状态...`, 'info');
            
            // 尝试PING设备确认在线状态
            const pingPacket = controller.buildPingPacket(deviceId);
            const pingResponse = await controller.sendDataWithCallback(deviceId, 0x01, pingPacket, 500);
            
            if (pingResponse && pingResponse.error === 0) {
                addLog(`设备 ${deviceId} 在线，状态正常`, 'success');
                return true;
            } else {
                addLog(`设备 ${deviceId} 无响应`, 'warning');
                return false;
            }
            
        } catch (error) {
            addLog(`设备 ${deviceId} 状态恢复失败: ${error.message}`, 'warning');
            return false;
        }
    }

    // 启动设备监控
    function startMonitoringSelectedDevice(deviceId) {
        if (!deviceId || !controller.isConnected) {
            console.log(`无法启动设备 ${deviceId} 监控: 设备未选择或控制器未连接`);
            return;
        }
        
        // 验证设备ID是否在设备列表中
        if (!deviceManager.getAllDevices().includes(deviceId)) {
            console.log(`设备 ${deviceId} 不在设备列表中，无法启动监控`);
            addLog(`错误: 设备 ${deviceId} 不在设备列表中`, 'error');
            return;
        }
        
        // 先快速检查设备状态
        recoverDeviceState(deviceId).then(recovered => {
            if (!recovered) {
                addLog(`设备 ${deviceId} 可能离线，延迟启动监控...`, 'warning');
                // 设备可能暂时离线，延迟重试
                setTimeout(() => {
                    startMonitoringSelectedDevice(deviceId);
                }, 2000);
                return;
            }
            
            // 停止之前的所有监控
            controller.stopAllMonitoring();
            
            // 短暂延迟确保之前的监控完全停止
            setTimeout(() => {
                addLog(`启动设备 ${deviceId} 的实时监控...`, 'info');
                
                try {
                    // 使用新的单个设备监控功能
                    const monitoringInfo = controller.startDeviceMonitoring(deviceId, (monitoredDeviceId, fullStatus, monitoringInfo) => {
                        // 只有当监控的设备是当前选中的设备时才更新显示
                        if (monitoredDeviceId === deviceManager.getSelectedDevice()) {
                            updateFullStatusDisplay(monitoredDeviceId, fullStatus, monitoringInfo);
                        }
                    });
                    
                    if (monitoringInfo) {
                        addLog(`设备 ${deviceId} 实时监控已启动`, 'success');
                    } else {
                        addLog(`设备 ${deviceId} 监控启动失败`, 'error');
                    }
                    
                } catch (error) {
                    console.error(`启动设备 ${deviceId} 监控失败:`, error);
                    addLog(`启动设备 ${deviceId} 监控失败: ${error.message}`, 'error');
                }
            }, 200);
        });
    }

    // 设备选择器变更事件
    const deviceSelector = document.getElementById('deviceSelector');
    deviceSelector.addEventListener('change', function() {
        const selectedDeviceId = parseInt(this.value);
        
        if (selectedDeviceId && !isNaN(selectedDeviceId)) {
            // 验证设备ID是否在有效范围内
            if (selectedDeviceId < 1 || selectedDeviceId > 252) {
                addLog('错误: 设备ID必须在1-252范围内', 'error');
                this.value = deviceManager.getSelectedDevice() || '';
                return;
            }
            
            // 检查连接状态
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                this.value = deviceManager.getSelectedDevice() || '';
                return;
            }
            
            // 停止之前的监控
            controller.stopAllMonitoring();
            
            // 短暂延迟后启动新设备的监控
            setTimeout(async () => {
                // 先尝试恢复设备状态
                const recovered = await recoverDeviceState(selectedDeviceId);
                
                const success = deviceManager.selectDevice(selectedDeviceId);
                if (success) {
                    addLog(`已选择设备 ${selectedDeviceId}`, 'success');
                    
                    if (recovered) {
                        // 启动新设备的监控
                        startMonitoringSelectedDevice(selectedDeviceId);
                    } else {
                        addLog(`设备 ${selectedDeviceId} 可能离线，监控已暂停`, 'warning');
                    }
                } else {
                    addLog(`错误: 设备 ${selectedDeviceId} 不在设备列表中`, 'error');
                    this.value = deviceManager.getSelectedDevice() || '';
                }
            }, 100);
        } else {
            // 没有选择设备时停止所有监控
            controller.stopAllMonitoring();
            deviceManager.selectDevice(null);
            addLog('未选择设备，已停止所有监控', 'warning');
        }
    });

    // 更新按钮状态
    function updateButtonStates(connected) {
        // 控制按钮 - 只有在连接时才启用
        const controlButtons = [
            changeIdBtn, readBaudrateBtn, setBaudrateBtn,
            readPositionBtn, setPositionBtn, readVelocityBtn, setVelocityBtn,
            readCurrentBtn, setCurrentBtn, enableTorqueBtn, disableTorqueBtn, 
            rebootBtn, resetBtn, readControlModeBtn, setControlModeBtn,
            readRegisterBtn, writeRegisterBtn,
            calibrateBtn, saveZeroBtn, readCalibrationBtn  // 校准按钮
        ];
        
        controlButtons.forEach(button => {
            if (button) {
                button.disabled = !connected;
            }
        });
        
        // 扫描按钮 - 只有在连接时才启用
        if (scanBtn) {
            scanBtn.disabled = !connected;
        }
        
        // 停止扫描按钮 - 初始状态下应该是禁用的
        if (stopScanBtn) {
            stopScanBtn.disabled = true;
        }
        
        // 连接/断开按钮状态
        if (connectBtn) connectBtn.disabled = connected;
        if (disconnectBtn) disconnectBtn.disabled = !connected;
        
        console.log(`按钮状态更新: 连接状态=${connected}, 控制按钮=${controlButtons.length}个`);
    }

    // 添加日志
    function addLog(message, type = 'info') {
        const now = new Date();
        const timeString = `[${now.getHours().toString().padStart(2, '0')}:${now.getMinutes().toString().padStart(2, '0')}:${now.getSeconds().toString().padStart(2, '0')}]`;
        
        const logItem = document.createElement('div');
        logItem.className = 'log-item';
        logItem.innerHTML = `<span class="log-time">${timeString}</span> <span class="log-${type}">${message}</span>`;
        
        monitorOutput.appendChild(logItem);
        monitorOutput.scrollTop = monitorOutput.scrollHeight;
    }

    // 更新完整状态显示 - 修复设备型号和固件版本显示
    function updateFullStatusDisplay(deviceId, fullStatus, monitoringInfo = null) {
        console.log(`更新设备 ${deviceId} 状态:`, fullStatus);
        
        // 添加设备连接状态指示
        if (fullStatus && fullStatus.model) {
            statusIndicator.classList.add('connected');
            statusText.textContent = '状态：已连接';
        } else {
            statusIndicator.classList.remove('connected');
            statusText.textContent = '状态：设备连接异常';
        }
        
        // 更新设备型号
        if (fullStatus.model !== null && fullStatus.model !== undefined) {
            const modelElement = document.getElementById('modelValue');
            modelElement.textContent = `SIAR-${fullStatus.model}`;
            modelElement.title = `设备型号: SIAR-${fullStatus.model}`;
        } else {
            const modelElement = document.getElementById('modelValue');
            modelElement.textContent = '';
            modelElement.title = '无法读取设备型号';
        }
        
        // 更新固件版本
        if (fullStatus.firmware !== null && fullStatus.firmware !== undefined) {
            const firmwareElement = document.getElementById('firmwareValue');
            if (fullStatus.firmware.full) {
                firmwareElement.textContent = fullStatus.firmware.full;
                firmwareElement.title = `主版本: ${fullStatus.firmware.major}, 次版本: ${fullStatus.firmware.minor}, 修订版本: ${fullStatus.firmware.patch}`;
            } else if (typeof fullStatus.firmware === 'number') {
                firmwareElement.textContent = `V${fullStatus.firmware}`;
                firmwareElement.title = '固件版本';
            } else {
                firmwareElement.textContent = '未知';
                firmwareElement.title = '未知';
            }
        } else {
            const firmwareElement = document.getElementById('firmwareValue');
            firmwareElement.textContent = '';
            firmwareElement.title = '无法读取固件版本';
        }
        
        // 更新当前模式
        if (fullStatus.operatingMode !== null && fullStatus.operatingMode !== undefined) {
            const modeElement = document.getElementById('modeValue');
            modeElement.textContent = fullStatus.operatingMode.name;
            
            modeElement.className = 'status-value';
            if (fullStatus.operatingMode.name.includes('失败')) {
                modeElement.classList.add('error');
            }
        }
        
        // 更新错误状态
        if (fullStatus.errorStatus !== null && fullStatus.errorStatus !== undefined) {
            const errorElement = document.getElementById('errorValue');
            const errorCard = errorElement.closest('.status-card');
            
            errorElement.textContent = fullStatus.errorStatus.errorText;
            
            errorElement.className = 'status-value';
            errorCard.className = 'status-card';
            
            if (fullStatus.errorStatus.hasError) {
                errorElement.classList.add('error');
                errorCard.classList.add('error');
            } else if (fullStatus.errorStatus.errorText === '读取失败') {
                errorElement.classList.add('warning');
                errorCard.classList.add('warning');
            } else {
                errorElement.classList.add('success');
                errorCard.classList.add('success');
            }
        }
        
        // 更新当前位置
        if (fullStatus.position !== null && fullStatus.position !== undefined) {
            document.getElementById('positionValue').textContent = fullStatus.position;
        }
        
        // 更新当前速度
        if (fullStatus.velocity !== null && fullStatus.velocity !== undefined) {
            document.getElementById('velocityValue').textContent = fullStatus.velocity;
        }
        
        // 更新当前电流
        if (fullStatus.current !== null && fullStatus.current !== undefined) {
            document.getElementById('currentValue').textContent = fullStatus.current;
        }
        
        // 更新电机温度
        if (fullStatus.temperature !== null && fullStatus.temperature !== undefined) {
            document.getElementById('temperatureValue').textContent = fullStatus.temperature;
        }
        
        // 更新输入电压
        if (fullStatus.voltage !== null && fullStatus.voltage !== undefined) {
            document.getElementById('voltageValue').textContent = fullStatus.voltage.toFixed(2);
        }
        
        // 添加监控状态信息
        if (monitoringInfo) {
            const monitoringStatus = controller.getMonitoringStatus();
            console.log(`监控状态: 当前设备=${monitoringStatus.currentDevice}, 活跃监控=${monitoringStatus.activeMonitorings.join(',')}`);
        }
        
        console.log(`设备 ${deviceId} 状态已更新完成`);
    }

    // 连接设备
    connectBtn.addEventListener('click', async function() {
        const baudRate = parseInt(document.getElementById('baudRate').value);
        
        addLog('正在连接设备...', 'info');
        connectBtn.disabled = true;
        
        try {
            // 注意：连接前不清空设备列表，保留之前的扫描结果
            // 也不自动恢复监控，需要用户手动操作
            
            const success = await controller.connect(baudRate);
            if (success) {
                isConnected = true;
                statusIndicator.classList.add('connected');
                statusText.textContent = '状态：已连接';
                updateButtonStates(true);
                addLog('设备连接成功', 'success');
                
                // 重要：不自动重新启动监控，需要用户手动选择设备
                // 保留设备列表，但监控需要用户手动触发
                
            } else {
                addLog('设备连接失败', 'error');
            }
        } catch (error) {
            addLog(`连接失败: ${error.message}`, 'error');
        } finally {
            connectBtn.disabled = false;
        }
    });

    // 断开连接 - 保留设备列表版本
    disconnectBtn.addEventListener('click', async function() {
        addLog('正在断开设备连接...', 'info');
        disconnectBtn.disabled = true;
        
        try {
            // 停止所有监控（但不清空设备列表）
            controller.stopAllMonitoring();
            
            const success = await controller.disconnect();
            if (success) {
                isConnected = false;
                statusIndicator.classList.remove('connected');
                statusText.textContent = '状态：已断开';
                
                // 只更新按钮状态，断开时禁用控制按钮但保留设备列表
                updateButtonStates(false);
                
                addLog('设备已断开连接，设备列表已保留', 'success');
                addLog('重新连接后需要手动选择设备进行操作', 'info');
            } else {
                addLog('断开连接失败', 'error');
            }
        } catch (error) {
            addLog(`断开连接失败: ${error.message}`, 'error');
        } finally {
            disconnectBtn.disabled = false;
        }
    });

    // 停止扫描按钮事件处理
    stopScanBtn.addEventListener('click', function() {
        if (controller.isScanning) {
            addLog('正在停止扫描...', 'warning');
            controller.stopScan();
            stopScanBtn.disabled = true;
            
            // 重新启用开始扫描按钮
            scanBtn.disabled = false;
            scanBtn.innerHTML = '<i class="fas fa-satellite-dish"></i> 开始扫描';
            
            addLog('扫描已停止', 'warning');
        }
    });

    // 扫描按钮事件处理
    scanBtn.addEventListener('click', async function() {
        // 添加连接状态检查
        if (!isConnected) {
            addLog('错误: 设备未连接，请先连接设备', 'error');
            return;
        }
        
        const startId = parseInt(document.getElementById('startId').value);
        const endId = parseInt(document.getElementById('endId').value);
        
        if (startId > endId) {
            addLog('错误: 起始ID不能大于结束ID', 'error');
            return;
        }
        
        // 清空之前的设备列表（扫描时清空，但断开连接时不清空）
        deviceManager.clearDevices();
        
        // 开始普通扫描模式
        startNormalScan(startId, endId);
    });
    
    // 普通扫描模式
    async function startNormalScan(startId, endId) {
        scanResult.innerHTML = '正在扫描设备...';
        
        addLog(`开始扫描设备 ID: ${startId} - ${endId}`, 'info');
        
        scanBtn.disabled = true;
        stopScanBtn.disabled = false; // 启用停止按钮
        scanBtn.innerHTML = '<i class="fas fa-sync fa-spin"></i> 扫描中...';
        
        try {
            const foundDevices = await controller.scanDevices(startId, endId, (message, type) => {
                // 实时更新扫描进度到日志
                addLog(message, type);
                
                // 从消息中提取找到的设备ID并添加到设备管理器
                if (type === 'success' && message.includes('找到设备')) {
                    const deviceIdMatch = message.match(/ID (\d+)/);
                    if (deviceIdMatch) {
                        const deviceId = parseInt(deviceIdMatch[1]);
                        deviceManager.addDevice(deviceId);
                    }
                }
            });
            
            // 扫描完成后禁用停止按钮
            stopScanBtn.disabled = true;
            
            // 显示最终结果
            if (foundDevices.length > 0) {
                scanResult.innerHTML = `扫描完成！找到 ${foundDevices.length} 个设备`;
                addLog(`扫描完成，找到设备: ${foundDevices.join(', ')}`, 'success');
                
                // 自动选择第一个设备，但延迟启动监控
                setTimeout(() => {
                    deviceManager.selectDevice(foundDevices[0]);
                    
                    // 延迟启动监控，确保界面稳定
                    setTimeout(() => {
                        startMonitoringSelectedDevice(foundDevices[0]);
                    }, 500);
                }, 100);
                
            } else {
                scanResult.innerHTML = controller.scanCancelled ? '扫描已取消' : '扫描完成！未找到任何设备';
                addLog(controller.scanCancelled ? '扫描已取消' : '扫描完成，未找到任何设备', 'warning');
            }
            
        } catch (error) {
            scanResult.innerHTML = `扫描失败: ${error.message}`;
            addLog(`扫描失败: ${error.message}`, 'error');
        } finally {
            scanBtn.disabled = false;
            stopScanBtn.disabled = true; // 确保停止按钮被禁用
            scanBtn.innerHTML = '<i class="fas fa-satellite-dish"></i> 开始扫描';
        }
    }

    // ========== 校准按钮事件处理 ==========

    // 校准按钮事件处理
    calibrateBtn.addEventListener('click', async function() {
        // 添加连接状态检查
        if (!isConnected) {
            addLog('错误: 设备未连接，请先连接设备', 'error');
            return;
        }
        
        const deviceId = deviceManager.getSelectedDevice();
        if (!deviceId) {
            addLog('错误: 请先选择设备', 'error');
            return;
        }
        
        // 添加确认对话框
        const confirmCalibrate = confirm('确定要执行设备校准吗？\n此操作将启动设备校准流程。');
        if (!confirmCalibrate) {
            addLog('用户取消校准操作', 'info');
            return;
        }
        
        calibrateBtn.disabled = true;
        calibrateBtn.innerHTML = '<i class="fas fa-spinner fa-spin"></i> 校准中...';
        
        try {
            addLog(`开始设备 ${deviceId} 校准...`, 'info');
            
            // 执行校准并获取结果
            const result = await controller.calibrateDevice(deviceId);
            
            if (result.success) {
                // 显示校准后的数值
                calibrationResultValue.textContent = result.calibrationValue.toString();
                addLog(`设备 ${deviceId} 校准完成，结果数值: ${result.calibrationValue}`, 'success');
            } else {
                addLog(`设备 ${deviceId} 校准失败`, 'error');
            }
            
        } catch (error) {
            addLog(`校准失败: ${error.message}`, 'error');
            // 显示错误数值
            calibrationResultValue.textContent = '-1';
        } finally {
            calibrateBtn.disabled = false;
            calibrateBtn.innerHTML = '<i class="fas fa-wrench"></i> 校准';
        }
    });

    // 保存零位按钮事件处理
    saveZeroBtn.addEventListener('click', async function() {
        // 添加连接状态检查
        if (!isConnected) {
            addLog('错误: 设备未连接，请先连接设备', 'error');
            return;
        }
        
        const deviceId = deviceManager.getSelectedDevice();
        if (!deviceId) {
            addLog('错误: 请先选择设备', 'error');
            return;
        }
        
        // 添加确认对话框
        const confirmSaveZero = confirm('确定要保存当前位置为零位吗？\n此操作将当前位置设置为电机零位。');
        if (!confirmSaveZero) {
            addLog('用户取消保存零位操作', 'info');
            return;
        }
        
        saveZeroBtn.disabled = true;
        saveZeroBtn.innerHTML = '<i class="fas fa-spinner fa-spin"></i> 保存中...';
        
        try {
            addLog(`开始保存设备 ${deviceId} 零位...`, 'info');
            
            // 执行保存零位并获取结果
            const result = await controller.saveZeroPosition(deviceId);
            
            if (result.success) {
                // 显示保存零位后的数值
                calibrationResultValue.textContent = result.calibrationValue.toString();
                addLog(`设备 ${deviceId} 零位保存完成，当前位置: ${result.position}, 校准结果: ${result.calibrationValue}`, 'success');
            } else {
                addLog(`设备 ${deviceId} 零位保存失败`, 'error');
            }
            
        } catch (error) {
            addLog(`保存零位失败: ${error.message}`, 'error');
            // 显示错误数值
            calibrationResultValue.textContent = '-1';
        } finally {
            saveZeroBtn.disabled = false;
            saveZeroBtn.innerHTML = '<i class="fas fa-save"></i> 保存零位';
        }
    });

    // 读取校准结果按钮事件处理
    readCalibrationBtn.addEventListener('click', async function() {
        // 添加连接状态检查
        if (!isConnected) {
            addLog('错误: 设备未连接，请先连接设备', 'error');
            return;
        }
        
        const deviceId = deviceManager.getSelectedDevice();
        if (!deviceId) {
            addLog('错误: 请先选择设备', 'error');
            return;
        }
        
        readCalibrationBtn.disabled = true;
        readCalibrationBtn.innerHTML = '<i class="fas fa-spinner fa-spin"></i> 读取中...';
        
        try {
            const result = await controller.readCalibrationResult(deviceId);
            // 显示读取到的校准数值
            calibrationResultValue.textContent = result.value.toString();
            addLog(`设备 ${deviceId} 当前校准结果: ${result.value}`, 'success');
        } catch (error) {
            addLog(`读取校准结果失败: ${error.message}`, 'error');
            calibrationResultValue.textContent = '-1';
        } finally {
            readCalibrationBtn.disabled = false;
            readCalibrationBtn.innerHTML = '<i class="fas fa-sync"></i> 读取';
        }
    });

    // ========== 控制按钮事件处理 ==========

    // 设置控制按钮事件处理（使用选中的设备ID）
    function setupControlButtons() {
        // 位置控制
        readPositionBtn.addEventListener('click', async function() {
            // 添加连接状态检查
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                return;
            }
            
            const deviceId = deviceManager.getSelectedDevice();
            if (!deviceId) {
                addLog('错误: 请先选择设备', 'error');
                return;
            }
            
            readPositionBtn.disabled = true;
            try {
                const position = await controller.readPosition(deviceId);
                document.getElementById('positionValue').textContent = position;
                addLog(`设备 ${deviceId} 当前位置: ${position}`, 'success');
            } catch (error) {
                addLog(`读取位置失败: ${error.message}`, 'error');
            } finally {
                readPositionBtn.disabled = false;
            }
        });

        setPositionBtn.addEventListener('click', async function() {
            // 添加连接状态检查
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                return;
            }
            
            const deviceId = deviceManager.getSelectedDevice();
            if (!deviceId) {
                addLog('错误: 请先选择设备', 'error');
                return;
            }
            
            const position = parseInt(positionInput.value);
            setPositionBtn.disabled = true;
            try {
                await controller.setPositionControl(deviceId, position);
                addLog(`设备 ${deviceId} 位置已设置为: ${position} (${positionToAngle(position)}°)`, 'success');
            } catch (error) {
                addLog(`设置位置失败: ${error.message}`, 'error');
            } finally {
                setPositionBtn.disabled = false;
            }
        });

        // 速度控制
        readVelocityBtn.addEventListener('click', async function() {
            // 添加连接状态检查
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                return;
            }
            
            const deviceId = deviceManager.getSelectedDevice();
            if (!deviceId) {
                addLog('错误: 请先选择设备', 'error');
                return;
            }
            
            readVelocityBtn.disabled = true;
            try {
                const velocity = await controller.readGoalVelocity(deviceId);
                const velocityInput = document.getElementById('velocityInput');
                if (velocityInput) {
                    velocityInput.value = velocity;
                }
                addLog(`设备 ${deviceId} 目标速度: ${velocity}`, 'success');
            } catch (error) {
                addLog(`读取目标速度失败: ${error.message}`, 'error');
            } finally {
                readVelocityBtn.disabled = false;
            }
        });

        setVelocityBtn.addEventListener('click', async function() {
            // 添加连接状态检查
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                return;
            }
            
            const deviceId = deviceManager.getSelectedDevice();
            if (!deviceId) {
                addLog('错误: 请先选择设备', 'error');
                return;
            }
            
            const velocityInput = document.getElementById('velocityInput');
            if (!velocityInput) {
                addLog('错误: 找不到速度输入框', 'error');
                return;
            }
            
            const velocity = parseInt(velocityInput.value);
            setVelocityBtn.disabled = true;
            try {
                await controller.setVelocityControl(deviceId, velocity);
                addLog(`设备 ${deviceId} 目标速度已设置为: ${velocity}`, 'success');
            } catch (error) {
                addLog(`设置目标速度失败: ${error.message}`, 'error');
            } finally {
                setVelocityBtn.disabled = false;
            }
        });

        // 电流控制
        readCurrentBtn.addEventListener('click', async function() {
            // 添加连接状态检查
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                return;
            }
            
            const deviceId = deviceManager.getSelectedDevice();
            if (!deviceId) {
                addLog('错误: 请先选择设备', 'error');
                return;
            }
            
            readCurrentBtn.disabled = true;
            try {
                const current = await controller.readCurrent(deviceId);
                const currentInput = document.getElementById('currentInput');
                if (currentInput) {
                    currentInput.value = current;
                }
                addLog(`设备 ${deviceId} 当前电流: ${current} mA`, 'success');
            } catch (error) {
                addLog(`读取当前电流失败: ${error.message}`, 'error');
            } finally {
                readCurrentBtn.disabled = false;
            }
        });

        setCurrentBtn.addEventListener('click', async function() {
            // 添加连接状态检查
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                return;
            }
            
            const deviceId = deviceManager.getSelectedDevice();
            if (!deviceId) {
                addLog('错误: 请先选择设备', 'error');
                return;
            }
            
            const currentInput = document.getElementById('currentInput');
            if (!currentInput) {
                addLog('错误: 找不到电流输入框', 'error');
                return;
            }
            
            const current = parseInt(currentInput.value);
            if (current < -2080 || current > 2080) {
                addLog('错误: 电流值必须在-2080到2080范围内 (单位: 0.01A)', 'error');
                return;
            }
            
            setCurrentBtn.disabled = true;
            try {
                await controller.setCurrentControl(deviceId, current);
                addLog(`设备 ${deviceId} 目标电流已设置为: ${current} (${(current/100).toFixed(2)}A)`, 'success');
            } catch (error) {
                addLog(`设置目标电流失败: ${error.message}`, 'error');
            } finally {
                setCurrentBtn.disabled = false;
            }
        });

        // 扭矩控制
        enableTorqueBtn.addEventListener('click', async function() {
            // 添加连接状态检查
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                return;
            }
            
            const deviceId = deviceManager.getSelectedDevice();
            if (!deviceId) {
                addLog('错误: 请先选择设备', 'error');
                return;
            }
            
            enableTorqueBtn.disabled = true;
            try {
                await controller.enableTorque(deviceId);
                addLog(`设备 ${deviceId} 扭矩已启用`, 'success');
            } catch (error) {
                addLog(`启用扭矩失败: ${error.message}`, 'error');
            } finally {
                enableTorqueBtn.disabled = false;
            }
        });

        disableTorqueBtn.addEventListener('click', async function() {
            // 添加连接状态检查
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                return;
            }
            
            const deviceId = deviceManager.getSelectedDevice();
            if (!deviceId) {
                addLog('错误: 请先选择设备', 'error');
                return;
            }
            
            disableTorqueBtn.disabled = true;
            try {
                await controller.disableTorque(deviceId);
                addLog(`设备 ${deviceId} 扭矩已禁用`, 'success');
            } catch (error) {
                addLog(`禁用扭矩失败: ${error.message}`, 'error');
            } finally {
                disableTorqueBtn.disabled = false;
            }
        });

        // 控制模式
        readControlModeBtn.addEventListener('click', async function() {
            // 添加连接状态检查
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                return;
            }
            
            const deviceId = deviceManager.getSelectedDevice();
            if (!deviceId) {
                addLog('错误: 请先选择设备', 'error');
                return;
            }
            
            readControlModeBtn.disabled = true;
            try {
                const modeInfo = await controller.readControlMode(deviceId);
                addLog(`设备 ${deviceId} 当前控制模式: ${modeInfo.name} (${modeInfo.value})`, 'success');
                document.getElementById('controlMode').value = modeInfo.value;
            } catch (error) {
                addLog(`读取控制模式失败: ${error.message}`, 'error');
            } finally {
                readControlModeBtn.disabled = false;
            }
        });

        setControlModeBtn.addEventListener('click', async function() {
            // 添加连接状态检查
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                return;
            }
            
            const deviceId = deviceManager.getSelectedDevice();
            if (!deviceId) {
                addLog('错误: 请先选择设备', 'error');
                return;
            }
            
            const mode = parseInt(document.getElementById('controlMode').value);
            setControlModeBtn.disabled = true;
            try {
                await controller.setControlMode(deviceId, mode);
                addLog(`设备 ${deviceId} 控制模式已设置为: ${mode}`, 'success');
            } catch (error) {
                addLog(`设置控制模式失败: ${error.message}`, 'error');
            } finally {
                setControlModeBtn.disabled = false;
            }
        });

        // 重启设备
        rebootBtn.addEventListener('click', async function() {
            // 添加连接状态检查
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                return;
            }
            
            const deviceId = deviceManager.getSelectedDevice();
            if (!deviceId) {
                addLog('错误: 请先选择设备', 'error');
                return;
            }
            
            addLog(`重启设备 ${deviceId}...`, 'warning');
            rebootBtn.disabled = true;
            
            try {
                await controller.rebootDevice(deviceId);
                addLog(`设备 ${deviceId} 重启命令已发送，设备将重新启动`, 'success');
                
                // 重启后需要重新连接
                setTimeout(async () => {
                    addLog('设备重启完成，请重新连接', 'info');
                }, 3000);
                
            } catch (error) {
                addLog(`重启设备失败: ${error.message}`, 'error');
            } finally {
                rebootBtn.disabled = false;
            }
        });

        // 恢复出厂设置
        resetBtn.addEventListener('click', async function() {
            // 添加连接状态检查
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                return;
            }
            
            const deviceId = deviceManager.getSelectedDevice();
            if (!deviceId) {
                addLog('错误: 请先选择设备', 'error');
                return;
            }
            
            addLog(`恢复设备 ${deviceId} 出厂设置...`, 'warning');
            resetBtn.disabled = true;
            
            try {
                await controller.resetToFactory(deviceId);
                addLog(`设备 ${deviceId} 恢复出厂设置命令已发送`, 'success');
                
                // 恢复出厂设置后需要重新连接
                setTimeout(async () => {
                    addLog('设备恢复出厂设置完成，请重新连接', 'info');
                }, 3000);
                
            } catch (error) {
                addLog(`恢复出厂设置失败: ${error.message}`, 'error');
            } finally {
                resetBtn.disabled = false;
            }
        });

        // 读取波特率
        readBaudrateBtn.addEventListener('click', async function() {
            // 添加连接状态检查
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                return;
            }
            
            const deviceId = deviceManager.getSelectedDevice();
            if (!deviceId) {
                addLog('错误: 请先选择设备', 'error');
                return;
            }
            
            // 验证连接状态
            if (!controller.isConnected) {
                addLog('错误: 设备未连接', 'error');
                return;
            }
            
            // 验证设备是否在监控中（确保设备在线）
            const monitoringStatus = controller.getMonitoringStatus();
            if (!monitoringStatus.activeMonitorings.includes(deviceId)) {
                addLog(`警告: 设备 ${deviceId} 可能离线，尝试读取...`, 'warning');
            }
            
            addLog(`读取设备 ${deviceId} 波特率...`, 'info');
            readBaudrateBtn.disabled = true;
            
            try {
                const baudrateInfo = await controller.readBaudrateWithRetry(deviceId, 3);
                addLog(`设备 ${deviceId} 当前波特率: ${baudrateInfo.text}`, 'success');
                
                document.getElementById('baudrateSelect').value = baudrateInfo.value;
                
            } catch (error) {
                addLog(`读取波特率失败: ${error.message}`, 'error');
                
                // 如果读取失败，尝试重新扫描设备状态
                addLog(`尝试重新扫描设备 ${deviceId} 状态...`, 'info');
                try {
                    await readSelectedDeviceStatus(deviceId);
                } catch (scanError) {
                    addLog(`设备 ${deviceId} 状态扫描失败: ${scanError.message}`, 'error');
                }
            } finally {
                readBaudrateBtn.disabled = false;
            }
        });

        // 设置波特率
        setBaudrateBtn.addEventListener('click', async function() {
            // 添加连接状态检查
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                return;
            }
            
            const deviceId = deviceManager.getSelectedDevice();
            if (!deviceId) {
                addLog('错误: 请先选择设备', 'error');
                return;
            }
            
            const baudrateValue = parseInt(document.getElementById('baudrateSelect').value);
            addLog(`设置设备 ${deviceId} 波特率: ${baudrateValue}`, 'info');
            setBaudrateBtn.disabled = true;
            
            try {
                const baudrateInfo = await controller.setBaudrate(deviceId, baudrateValue);
                addLog(`设备 ${deviceId} 波特率已设置为: ${baudrateInfo.text}`, 'success');
                
                // 自动重新连接
                addLog('正在使用新波特率重新连接设备...', 'info');
                
                await controller.disconnect();
                
                const baudrateMap = {
                    0: 9600,
                    1: 57600, 
                    2: 115200,
                    3: 1000000,
                    4: 2000000,
					5: 3000000,
					6: 4000000,
					7: 6000000,
                };
                const newBaudrate = baudrateMap[baudrateValue];
                
                const success = await controller.connect(newBaudrate);
                if (success) {
                    isConnected = true;
                    statusIndicator.classList.add('connected');
                    statusText.textContent = '状态：已连接';
                    updateButtonStates(true);
                    addLog(`重新连接成功，使用新波特率: ${baudrateInfo.text}`, 'success');
                } else {
                    addLog('重新连接失败，请手动重新连接', 'error');
                }
                
            } catch (error) {
                addLog(`设置波特率失败: ${error.message}`, 'error');
            } finally {
                setBaudrateBtn.disabled = false;
            }
        });

        // 更改设备ID
        changeIdBtn.addEventListener('click', async function() {
            // 添加连接状态检查
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                return;
            }
            
            const deviceId = deviceManager.getSelectedDevice();
            if (!deviceId) {
                addLog('错误: 请先选择设备', 'error');
                return;
            }
            
            const newId = parseInt(document.getElementById('newId').value);
            
            if (newId < 1 || newId > 252) {
                addLog('错误: 设备ID必须在1-252范围内', 'error');
                return;
            }
            
            if (newId === deviceId) {
                addLog('错误: 新设备ID与当前ID相同', 'error');
                return;
            }
            
            // 检查新ID是否已被其他设备占用
            const allDevices = deviceManager.getAllDevices();
            if (allDevices.includes(newId)) {
                addLog(`错误: 设备ID ${newId} 已被其他设备占用`, 'error');
                return;
            }
            
            addLog(`开始更改设备ID: ${deviceId} -> ${newId}`, 'info');
            changeIdBtn.disabled = true;
            
            try {
                // 停止当前设备的监控
                controller.stopDeviceMonitoring(deviceId);
                
                // 使用改进的设备ID更改方法
                addLog('发送设备ID更改命令...', 'info');
                await controller.changeDeviceIdWithVerification(deviceId, newId, 3);
                
                // 更新设备管理器中的设备ID
                deviceManager.changeDeviceId(deviceId, newId);
                
                // 更新当前ID输入框
                document.getElementById('currentId').value = newId;
                
                addLog(`✓ 设备ID更改成功: ${deviceId} -> ${newId}`, 'success');
                
                // 短暂延迟后重新连接和监控新设备
                setTimeout(async () => {
                    addLog(`正在重新连接设备 ${newId}...`, 'info');
                    
                    // 重新启动新设备的监控
                    startMonitoringSelectedDevice(newId);
                    
                    addLog(`设备 ${newId} 已重新连接并开始监控`, 'success');
                }, 800);
                
            } catch (error) {
                console.error('设备ID更改失败:', error);
                
                if (error.message.includes('验证成功') || error.message.includes('更改成功')) {
                    // 实际上更改成功了，只是验证过程有问题
                    addLog(`设备ID更改成功: ${deviceId} -> ${newId} (验证过程有警告)`, 'warning');
                    
                    // 即使验证有警告，也更新设备管理器
                    deviceManager.changeDeviceId(deviceId, newId);
                    document.getElementById('currentId').value = newId;
                    
                    // 重新启动新设备的监控
                    setTimeout(() => {
                        startMonitoringSelectedDevice(newId);
                    }, 800);
                } else {
                    addLog(`设备ID更改失败: ${error.message}`, 'error');
                    
                    // 更改失败，确保设备管理器状态正确
                    deviceManager.selectDevice(deviceId);
                    
                    // 重新启动旧设备的监控
                    setTimeout(() => {
                        startMonitoringSelectedDevice(deviceId);
                    }, 500);
                }
            } finally {
                changeIdBtn.disabled = false;
            }
        });

        // 读寄存器
        readRegisterBtn.addEventListener('click', async function() {
            // 添加连接状态检查
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                return;
            }
            
            const deviceId = deviceManager.getSelectedDevice();
            if (!deviceId) {
                addLog('错误: 请先选择设备', 'error');
                return;
            }
            
            const address = parseInt(document.getElementById('readRegAddress').value);
            const length = parseInt(document.getElementById('readRegLength').value);
            
            if (isNaN(address) || address < 0 || address > 65535) {
                addLog('错误: 寄存器地址必须在0-65535范围内', 'error');
                return;
            }
            
            addLog(`读取设备 ${deviceId} 寄存器: 地址=0x${address.toString(16)}, 长度=${length}字节`, 'info');
            readRegisterBtn.disabled = true;
            
            try {
                const result = await controller.readRegister(deviceId, address, length);
                addLog(`寄存器读取成功: 地址=0x${address.toString(16)}, 值=${result.value} (${result.hexValue})`, 'success');
                document.getElementById('readRegValue').value = result.value;
            } catch (error) {
                addLog(`读取寄存器失败: ${error.message}`, 'error');
            } finally {
                readRegisterBtn.disabled = false;
            }
        });
        
        // 写寄存器
        writeRegisterBtn.addEventListener('click', async function() {
            // 添加连接状态检查
            if (!isConnected) {
                addLog('错误: 设备未连接，请先连接设备', 'error');
                return;
            }
            
            const deviceId = deviceManager.getSelectedDevice();
            if (!deviceId) {
                addLog('错误: 请先选择设备', 'error');
                return;
            }
            
            const address = parseInt(document.getElementById('writeRegAddress').value);
            const length = parseInt(document.getElementById('writeRegLength').value);
            const value = parseInt(document.getElementById('writeRegValue').value);
            
            if (isNaN(address) || address < 0 || address > 65535) {
                addLog('错误: 寄存器地址必须在0-65535范围内', 'error');
                return;
            }
            
            if (isNaN(value)) {
                addLog('错误: 写入值必须是有效数字', 'error');
                return;
            }
            
            addLog(`写入设备 ${deviceId} 寄存器: 地址=0x${address.toString(16)}, 值=${value}, 长度=${length}字节`, 'info');
            writeRegisterBtn.disabled = true;
            
            try {
                await controller.writeRegister(deviceId, address, value, length);
                addLog(`寄存器写入成功: 地址=0x${address.toString(16)}, 值=${value}`, 'success');
            } catch (error) {
                addLog(`写入寄存器失败: ${error.message}`, 'error');
            } finally {
                writeRegisterBtn.disabled = false;
            }
        });
    }

    // 初始化控制按钮
    setupControlButtons();

    // 初始化位置控制滑块
    initializePositionSlider();

    // 清除监控日志
    clearMonitorBtn.addEventListener('click', function() {
        monitorOutput.innerHTML = '';
        addLog('监控日志已清除', 'info');
    });

    // 初始化按钮状态
    updateButtonStates(false);
    
    // 初始化日志
    addLog('支持Web Serial API真实硬件连接', 'info');
    addLog('请使用Chrome/Edge浏览器并允许串口访问权限', 'warning');
});
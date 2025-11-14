import xlrd
import os
import sys
import re

# 用于第二代头部模型 过渡的表情、口型数据转换

def check():
    ret = True
    workbook = xlrd.open_workbook("02_过渡表情_1011.csv")
    sheet27 = None
    for s in workbook.sheets():
        if s.name.lower() == "sheet27":
            sheet27 = s
            break
    if sheet27 is None:
        print("未找到sheet27，无法校验！")
        return False
    headers = [str(cell.value) for cell in sheet27.row(0)]
    min_col = None
    max_col = None
    for idx, col_name in enumerate(headers):
        if "min" in col_name.lower():
            min_col = idx
        if "max" in col_name.lower():
            max_col = idx
    if min_col is None or max_col is None:
        print("sheet27缺少 min 或 max 列，无法校验！")
        return False
    error_messages = []
    for row_idx in range(1, sheet27.nrows):
        row = sheet27.row(row_idx)
        min_val = row[min_col].value if min_col < len(row) else None
        max_val = row[max_col].value if max_col < len(row) else None
        try:
            min_num = float(min_val)
            max_num = float(max_val)
            if min_num > max_num:
                error_messages.append(f"第{row_idx+1}行 min > max, min={min_num}, max={max_num}")
                ret = False
        except (ValueError, TypeError):
            error_messages.append(f"第{row_idx+1}行 min/max 不是有效数字: min={min_val}, max={max_val}")
            ret = False
    if error_messages:
        for msg in error_messages:
            print(msg)
    return ret

# 将数据转换为C数组格式
#将每个情绪的值通过Vnor = (V - Vmin) / (Vmax - Vmin)转换为0-1之间的值
# 然后将每个情绪的值组成一个长度为30数组，生成C结构体数据
def generate_c_code(sheet, output_file):
    headers = [str(cell.value) for cell in sheet.row(0)]
    # 读取sheet27的max/min数组
    global g_min_list, g_max_list
    min_list = g_min_list
    max_list = g_max_list
    # 输出结构体
    for col_idx in range(1, len(headers)):
        col_name = headers[col_idx]
        if '-' in col_name:
            emotion, index = col_name.split('-')
            index = int(index)
        else:
            emotion = col_name
            index = col_idx
        # struct_name = f"{emotion.lower()}_emo_{index}"
        #清除字符串最后数字
        emotion_lower = emotion.lower()  # 先转小写：得到 "happy_first_3"
        # 清理末尾的数字（如 "3"）：循环移除末尾的数字字符
        while emotion_lower and emotion_lower[-1].isdigit():
            emotion_lower = emotion_lower[:-1]  # 移除最后一个字符
        struct_name = f"{emotion_lower}emo_{index}"
        enum_name = f"APP_FACE_{emotion.upper()}"
        output_file.write(f"// 情绪: {emotion}, 编号: {index}\n")
        output_file.write(f"const App_Face_Emo_t {struct_name} = {{{enum_name}, {{")
        arr = []
        for row_idx in range(1, sheet.nrows):
            cell_value = sheet.cell(row_idx, col_idx).value
            try:
                v = float(cell_value)
                vmin = float(min_list[row_idx-1])
                vmax = float(max_list[row_idx-1])
                if v > vmax:
                    v = vmax
                elif v < vmin:
                    v = vmin
                if vmax == vmin:
                    nor = 0.0
                else:
                    nor = (v - vmin) / (vmax - vmin)
                arr.append(f"{nor:.5f}")
            except:
                arr.append("0.00000")
        output_file.write(", ".join(arr))
        output_file.write("}};\n\n")

def limit_transtoC():
    workbook = xlrd.open_workbook("02_过渡表情_1011.csv")
    table = workbook.sheets()[0]
    max_col = table.col_values(12)[1:]
    min_col = table.col_values(13)[1:]
    max_val = []
    min_val = []
    for i in range(29):
        max_val.append(int(max_col[i]))
        min_val.append(int(min_col[i]))
    # 生成C数组代码
    max_array_str = ", ".join(map(str, max_val))
    min_array_str = ", ".join(map(str, min_val))
    max_array = f"const uint16_t max_pos[30] = {{{max_array_str}}};"
    min_array = f"const uint16_t min_pos[30] = {{{min_array_str}}};"
    
    return [max_array, min_array]

def generate_c_file_by_template(xls_path, output_path):
    workbook = xlrd.open_workbook(xls_path)
    # 读取sheet27的max/min数组
    min_list = []
    max_list = []
    for s in workbook.sheets():
        if s.name.lower() == "sheet27":
            headers = [str(cell.value) for cell in s.row(0)]
            min_col = None
            max_col = None
            for idx, col_name in enumerate(headers):
                if "min" in col_name.lower():
                    min_col = idx
                if "max" in col_name.lower():
                    max_col = idx
            if min_col is None or max_col is None:
                print(f"警告：sheet27 缺少 min 或 max 列")
                return
            for row_idx in range(1, s.nrows):
                min_list.append(s.cell(row_idx, min_col).value)
                max_list.append(s.cell(row_idx, max_col).value)
            break
    # 全局变量供 generate_c_code 使用
    global g_min_list, g_max_list
    g_min_list = min_list
    g_max_list = max_list
    with open(output_path, "w", encoding="utf-8") as f:
        f.write('#include "APP_Face_Data.h"\n\n')
        for sheet in workbook.sheets():
            sheet_name = sheet.name.lower()
            if sheet_name == "sheet26":
                # 特殊处理sheet26
                headers = [str(cell.value) for cell in sheet.row(0)]
                # 查找min/max列
                min_col = None
                max_col = None
                for idx, col_name in enumerate(headers):
                    if "min" in col_name.lower():
                        min_col = idx
                    if "max" in col_name.lower():
                        max_col = idx
                if min_col is None or max_col is None:
                    print("sheet26缺少min或max列，无法处理！")
                    continue
                # 依次处理每一列（嘴型）
                for col_idx in range(1, len(headers)):
                    col_name = headers[col_idx]
                    # 枚举量依次为Mouse_Shape_e定义顺序
                    enum_names = ["MOUSE_STATE_A", "MOUSE_STATE_O", "MOUSE_STATE_E", "MOUSE_STATE_I", "MOUSE_STATE_U", "MOUSE_STATE_V", "MOUSE_STATE_OFF"]
                    if col_idx-1 < len(enum_names):
                        enum_name = enum_names[col_idx-1]
                    else:
                        enum_name = f"MOUSE_STATE_{col_idx-1}"
                    struct_name = f"mouse_shape_{col_name.lower()}"
                    f.write(f"// 嘴型: {col_name}\n")
                    f.write(f"const App_Face_Shape_t {struct_name} = {{{enum_name}, {{")
                    arr = []
                    for row_idx in range(1, sheet.nrows):
                        cell_value = sheet.cell(row_idx, col_idx).value
                        vmin = sheet.cell(row_idx, min_col).value
                        vmax = sheet.cell(row_idx, max_col).value
                        try:
                            v = float(cell_value)
                            vmin = float(vmin)
                            vmax = float(vmax)
                            if v > vmax:
                                v = vmax
                            elif v < vmin:
                                v = vmin
                            if vmax == vmin:
                                nor = 0.0
                            else:
                                nor = (v - vmin) / (vmax - vmin)
                            arr.append(f"{nor:.5f}")
                        except:
                            arr.append("0.00000")
                    f.write(", ".join(arr))
                    f.write("}};\n\n")
            elif sheet_name.startswith("sheet") and sheet_name != "sheet27":
                generate_c_code(sheet, f)
        # 最后输出一次sheet27的min/max数组
        f.write(f"// sheet27 最小值数组\n")
        f.write(f"const uint16_t min_pos[30] = {{")
        for v in min_list:
            try:
                f.write(f"{float(v):.0f}, ")
            except:
                f.write("0.0, ")
        f.write("};\n\n")
        f.write(f"// sheet27 最大值数组\n")
        f.write(f"const uint16_t max_pos[30] = {{")
        for v in max_list:
            try:
                f.write(f"{float(v):.0f}, ")
            except:
                f.write("0.0, ")
        f.write("};\n\n")

def read_existing_c_file(file_path):
    """读取现有的C文件内容"""
    try:
        with open(file_path, "r", encoding="utf-8") as f:
            return f.read()
    except FileNotFoundError:
        return None
    except Exception as e:
        print(f"读取文件时出错：{e}")
        return None

def update_c_file_content(existing_content, new_content, flags):
    """
    更新C文件内容，根据标志位决定替换哪些部分
    """
    if existing_content is None:
        # 如果文件不存在，直接生成新内容
        return new_content
    
    if 'All' in flags:
        # 如果是All标志，直接返回新内容（覆盖）
        return new_content
    
    if 'None' in flags:
        # 如果是None标志，返回原内容不做修改
        return existing_content
    
    updated_content = existing_content
    
    # 处理表情数据更新
    if 'Emo' in flags:
        # 提取新生成的表情结构体
        emo_structs = array_transtoC()
        
        for struct in emo_structs:
            # 从结构体定义中提取变量名
            match = re.search(r'const App_Face_Emo_t (\w+)', struct)
            if match:
                var_name = match.group(1)
                # 使用有效的匹配模式：匹配到双分号结尾
                pattern = rf'const App_Face_Emo_t {var_name} = .*?}};'
                replacement = struct  # struct已经包含了分号，无需再添加
                
                if re.search(pattern, updated_content, re.MULTILINE | re.DOTALL):
                    updated_content = re.sub(pattern, replacement, updated_content, flags=re.MULTILINE | re.DOTALL)
                    print(f"更新了表情结构体: {var_name}")
                else:
                    # 如果找不到现有定义，在合适的位置添加
                    # 首先尝试找到表情数据区域
                    emo_section_pattern = r'(// ============ 表情数据结构体 ============\s*\n)'
                    if re.search(emo_section_pattern, updated_content):
                        # 在表情数据区域的末尾添加，但要在限制数组区域之前
                        limit_section_pattern = r'(\n\s*// ============ 舵机位置限制数组 ============)'
                        if re.search(limit_section_pattern, updated_content):
                            # 在限制数组区域之前添加
                            updated_content = re.sub(limit_section_pattern, 
                                                    f'\n{replacement}\n\\1', updated_content)
                        else:
                            # 在文件末尾添加
                            updated_content += f'\n{replacement}\n'
                        print(f"添加了新的表情结构体: {var_name}")
                    else:
                        # 如果没有表情数据区域，在#include之后添加
                        include_pattern = r'(#include\s+"APP_Face_Data\.h"\s*\n)'
                        if re.search(include_pattern, updated_content):
                            updated_content = re.sub(include_pattern, 
                                                    f'\\1\n// ============ 表情数据结构体 ============\n{replacement}\n\n', 
                                                    updated_content)
                        else:
                            # 在文件开头添加
                            updated_content = f"// ============ 表情数据结构体 ============\n{replacement}\n\n" + updated_content
                        print(f"创建了表情数据区域并添加了结构体: {var_name}")
    
    # 处理限制数组更新
    if 'Limit' in flags:
        limits = limit_transtoC()
        
        for limit in limits:
            # 从数组定义中提取变量名
            match = re.search(r'const uint16_t (\w+)', limit)
            if match:
                var_name = match.group(1)
                # 使用有效的匹配模式
                pattern = rf'const uint16_t {var_name}\[30\] = .*?}};'
                replacement = limit  # limit已经包含了分号，无需再添加
                
                if re.search(pattern, updated_content, re.MULTILINE | re.DOTALL):
                    updated_content = re.sub(pattern, replacement, updated_content, flags=re.MULTILINE | re.DOTALL)
                    print(f"更新了限制数组: {var_name}")
                else:
                    # 如果找不到现有定义，在合适的位置添加
                    # 首先尝试找到限制数组区域
                    limit_section_pattern = r'(// ============ 舵机位置限制数组 ============\s*\n)'
                    if re.search(limit_section_pattern, updated_content):
                        # 在限制数组区域之后添加
                        updated_content = re.sub(limit_section_pattern, 
                                                f'\\1{replacement}\n', updated_content)
                        print(f"在限制数组区域添加了数组: {var_name}")
                    else:
                        # 如果没有限制数组区域，在文件末尾添加
                        updated_content += f"\n// ============ 舵机位置限制数组 ============\n{replacement}\n"
                        print(f"创建了限制数组区域并添加了数组: {var_name}")
    
    return updated_content

def write_c_file(content, output_path="APP_Face_Data1_temp.c", flags=['All']):
    """
    写入C文件，支持增量更新
    """
    try:
        # 读取现有文件内容
        existing_content = read_existing_c_file(output_path)
        
        # 生成新内容
        if 'None' in flags:
            print("标志位为'None'，跳过文件更新")
            return True
            
        if existing_content is None:
            # 文件不存在，创建新文件
            final_content = content
            operation = "创建"
        else:
            # 文件存在，进行增量更新
            final_content = update_c_file_content(existing_content, content, flags)
            operation = "更新"
        
        # 写入文件
        with open(output_path, "w", encoding="utf-8") as f:
            f.write(final_content)
        
        flag_str = ", ".join(flags)
        print(f"成功{operation}C文件：{output_path} (标志位: {flag_str})")
        return True
        
    except Exception as e:
        print(f"写入文件时出错：{e}")
        return False

def parse_flags(args):
    """
    解析命令行参数中的标志位
    支持的标志位：All, None, Emo, Limit
    """
    flags = []
    valid_flags = ['All', 'None', 'Emo', 'Limit']
    
    for arg in args:
        if arg in valid_flags:
            flags.append(arg)
        elif arg.startswith('--'):
            # 移除前缀并转换为首字母大写
            flag = arg[2:].capitalize()
            if flag in valid_flags:
                flags.append(flag)
    
    # 如果没有指定任何标志位，默认为All
    if not flags:
        flags = ['All']
    
    # 检查冲突
    if 'None' in flags and len(flags) > 1:
        print("警告: 'None'标志位与其他标志位冲突，将忽略其他标志位")
        flags = ['None']
    
    if 'All' in flags and len(flags) > 1:
        print("警告: 'All'标志位与其他标志位冲突，将使用'All'覆盖其他标志位")
        flags = ['All']
    
    return flags

def print_usage():
    """打印使用说明"""
    print("使用方法:")
    print("  python xls表格处理.py [输出文件路径] [标志位...]")
    print("")
    print("标志位选项:")
    print("  All    - 生成全部内容 (默认)")
    print("  None   - 不生成任何内容，保持文件不变")
    print("  Emo    - 只更新表情数据结构体")
    print("  Limit  - 只更新舵机位置限制数组")
    print("")
    print("示例:")
    print("  python xls表格处理.py                    # 生成全部内容")
    print("  python xls表格处理.py All                # 生成全部内容")
    print("  python xls表格处理.py Emo                # 只更新表情数据")
    print("  python xls表格处理.py Limit              # 只更新限制数组")
    print("  python xls表格处理.py Emo Limit          # 更新表情数据和限制数组")
    print("  python xls表格处理.py output.c Emo       # 输出到指定文件并只更新表情数据")
    print("  python xls表格处理.py --emo --limit      # 使用--前缀的标志位")

def main():
    # 处理命令行参数
    args = sys.argv[1:]
    
    # 检查是否需要显示帮助
    if '--help' in args or '-h' in args:
        print_usage()
        sys.exit(0)
    
    # 解析输出路径和标志位
    output_path = "APP_Face_Data1_temp.c"
    flag_args = []
    
    for arg in args:
        if arg.endswith('.c') or arg.endswith('.h') or '/' in arg or '\\' in arg:
            # 这可能是文件路径
            output_path = arg
        else:
            # 这可能是标志位
            flag_args.append(arg)
    
    # 解析标志位
    flags = parse_flags(flag_args)
    
    # 确保输出路径是绝对路径
    if not os.path.isabs(output_path):
        script_dir = os.path.dirname(os.path.abspath(__file__))
        output_path = os.path.join(script_dir, output_path)
    
    try:
        # 首先检查表情.xls是否存在
        xls_file = os.path.join(os.path.dirname(os.path.abspath(__file__)), "02_过渡表情_1011.csv")
        if not os.path.exists(xls_file):
            print(f"错误: 找不到表情数据文件 '{xls_file}'")
            sys.exit(2)
        
        # 显示当前操作信息
        flag_str = ", ".join(flags)
        print(f"处理模式: {flag_str}")
        
        print(f"输出文件: {output_path}")
        
        # 如果标志位是None，跳过数据校验
        if 'None' in flags:
            print("标志位为'None'，跳过所有处理")
            sys.exit(0)
        
        check_result = check()
        if check_result:
            print("数据校验通过,开始转换C结构体...")
            generate_c_file_by_template(xls_file, output_path)
            print(f"数据转换完成！输出文件: {output_path}")
            sys.exit(0)
        else:
            print("数据校验失败，存在异常值，请修复后再运行转换！")
            sys.exit(1)
    except Exception as e:
        print(f"处理过程中发生错误: {str(e)}")
        import traceback
        traceback.print_exc()
        sys.exit(3)

if __name__ == "__main__":
    main()
           
            
            
        
    

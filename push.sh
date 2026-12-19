#!/bin/bash

# 设置 UTF-8 编码 (有点多余)
export LANG=en_US.UTF-8
export LC_ALL=en_US.UTF-8

# 清理 dev:private 可能残留的私有明文文件
if [ -d "../HXLoLi-imouto" ]; then
    echo "🧹 清理私有页面残留文件..."
    pnpm clean:private 2>/dev/null || true
fi

# 执行构建侧边栏的 Node 脚本
node ./scripts/generateSidebar.js
node ./scripts/generateAiDocsSidebar.js

# 检查是否传入了参数
if [ $# -eq 0 ]; then
    git add .
    echo "📊 生成 Markdown 字数统计 (docs/blog vs ai-docs)..."
    pnpm dlx ts-node ./scripts/count-md-words.ts "Codeing..."
    echo "Please enter the submission information and call in the format of: ./push.sh 'commitMsg'"
else
    commit_message="$1"
    echo "commit: $commit_message"
    git add .
    echo "📊 生成 Markdown 字数统计 (docs/blog vs ai-docs)..."
    pnpm dlx ts-node ./scripts/count-md-words.ts "$commit_message"
    git add .
    git commit -m "$commit_message"
    git push origin
fi
